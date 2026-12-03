//! A fabrics port with dynamic controllers (features `tcp` / `rdma`).
//!
//! Without a port, a controller answers one association: the Connect of the admin queue binds it, the I/O
//! connections after it join that association, and a second host is turned away.  A [`FabricsPort`] sits in front
//! of one controller (the *primary*) and gives each Connect with CNTLID FFFFh a controller of its own, as the
//! dynamic controller model of NVMe over Fabrics does:
//!
//! * The first admin Connect takes the primary controller, if no association owns it.  Every other admin Connect
//!   creates a controller with [`Ssd::add_controller`]: its own registers, queues, features, Async Event state,
//!   Keep Alive Timer and host memory over the same media, namespaces and reservations.  The subsystem holds at most
//!   [`DYNAMIC_SLOTS`](crate::subsystem::DYNAMIC_SLOTS); a Connect beyond that gets Connect Controller Busy.
//! * The Connect response carries the controller identifier in DW0.  I/O Connects name it in their data, and the port
//!   hands them to that controller.  A name that no controller has is refused by the primary (invalid parameters).
//! * A dynamic controller ends with its association: when every connection it has is closed (the host disconnected,
//!   its Keep Alive Timer expired, CC.EN was cleared) it leaves the subsystem and its CNTLID can be handed out again.
//! * TCP: the connection is accepted by the primary (the Initialize Connection handshake needs no controller) and
//!   moves to the controller its Connect names.  RDMA: the CM request names the controller already.
//! * [`FabricsPort::drive`] runs the primary and every dynamic controller's firmware beside the caller's future.
//!
//! Not modelled: discovery, secure channel, a persistent (static) controller model other than the primary, per
//! controller reservation attribution beyond the host identifier (see MULTICTRL.md).

use alloc::boxed::Box;
use alloc::rc::Rc;
use alloc::vec::Vec;
use core::cell::{Cell, RefCell};
use core::future::{poll_fn, Future};
use core::ops::Deref;
use core::pin::Pin;
use core::task::Poll;

use crate::config::MAX_IO_QUEUES;
#[cfg(feature = "tcp")]
use crate::fabrics::*;
#[cfg(feature = "tcp")]
use crate::nvme::*;
use crate::system::Ssd;

#[cfg(feature = "rdma")]
use crate::nvmerdma::*;
#[cfg(feature = "tcp")]
use crate::nvmetcp::*;

/// How often [`FabricsPort::drive`] looks for controllers whose Keep Alive Timer ran out.
pub const REAP_MS: u64 = 50;

type Task<'a> = Pin<Box<dyn Future<Output = ()> + 'a>>;

/// A controller the port routes to: the primary, or a dynamic one.
#[derive(Debug)]
pub enum Ctrl<'a> {
    Primary(&'a Ssd),
    Dynamic(Rc<Ssd>),
}

impl Deref for Ctrl<'_> {
    type Target = Ssd;
    fn deref(&self) -> &Ssd {
        match self {
            Ctrl::Primary(s) => s,
            Ctrl::Dynamic(s) => s,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Owner {
    Primary,
    Dynamic(usize),
}

struct Dyn {
    ssd: Rc<Ssd>,
    /// Controller slot in the subsystem.
    ix: usize,
}

struct PConn {
    owner: Owner,
    local: u16,
    /// Admin queue connection (set when its Connect / CM request is routed).
    admin: bool,
    /// The Connect has been routed: bytes go straight to the owner.
    #[cfg_attr(not(feature = "tcp"), allow(dead_code))]
    bound: bool,
    /// Its controller was destroyed.
    gone: bool,
    /// The host has closed it (`tcp_close` / `rdma_disconnect`): the slot can carry a new connection.
    freed: bool,
    /// Bytes of an unbound TCP connection not yet forwarded (a partial PDU).
    #[cfg_attr(not(feature = "tcp"), allow(dead_code))]
    pre: Vec<u8>,
}

/// Counters of the port.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PortStats {
    /// Dynamic controllers created / destroyed.
    pub created: u64,
    pub destroyed: u64,
    /// Admin Connects refused because the subsystem has no controller slot left.
    pub refused: u64,
}

pub struct FabricsPort<'a> {
    primary: &'a Ssd,
    dynamic: RefCell<Vec<Option<Dyn>>>,
    tasks: RefCell<Vec<(usize, Task<'a>)>>,
    new_tasks: RefCell<Vec<(usize, Task<'a>)>>,
    #[cfg(feature = "tcp")]
    tcp: RefCell<Vec<PConn>>,
    #[cfg(feature = "rdma")]
    rdma: RefCell<Vec<PConn>>,
    busy: Cell<u32>,
    stats: Cell<PortStats>,
}

impl<'a> core::fmt::Debug for FabricsPort<'a> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("FabricsPort").finish_non_exhaustive()
    }
}

impl<'a> FabricsPort<'a> {
    pub fn new(primary: &'a Ssd) -> Self {
        FabricsPort {
            primary,
            dynamic: RefCell::new(Vec::new()),
            tasks: RefCell::new(Vec::new()),
            new_tasks: RefCell::new(Vec::new()),
            #[cfg(feature = "tcp")]
            tcp: RefCell::new(Vec::new()),
            #[cfg(feature = "rdma")]
            rdma: RefCell::new(Vec::new()),
            busy: Cell::new(0),
            stats: Cell::new(PortStats::default()),
        }
    }

    pub fn stats(&self) -> PortStats {
        self.stats.get()
    }

    /// Controller identifiers of the controllers the subsystem has now.
    pub fn controller_ids(&self) -> Vec<u16> {
        self.reap();
        self.primary.sub.controller_ids()
    }

    /// Dynamic controllers alive.
    pub fn dynamic_count(&self) -> usize {
        self.reap();
        self.dynamic.borrow().iter().flatten().count()
    }

    /// The controller with identifier `cntlid`.
    pub fn controller(&self, cntlid: u16) -> Option<Ctrl<'a>> {
        if cntlid == self.primary.cntlid() {
            return Some(Ctrl::Primary(self.primary));
        }
        self.dynamic.borrow().iter().flatten().find(|d| d.ssd.cntlid() == cntlid).map(|d| Ctrl::Dynamic(d.ssd.clone()))
    }

    fn ctrl_of(&self, o: Owner) -> Ctrl<'a> {
        match o {
            Owner::Primary => Ctrl::Primary(self.primary),
            Owner::Dynamic(i) => match self.dynamic.borrow().get(i).and_then(|d| d.as_ref()) {
                Some(d) => Ctrl::Dynamic(d.ssd.clone()),
                None => Ctrl::Primary(self.primary),
            },
        }
    }

    fn owner_of_cntlid(&self, cntlid: u16) -> Option<Owner> {
        if cntlid == self.primary.cntlid() {
            return Some(Owner::Primary);
        }
        self.dynamic.borrow().iter().position(|d| d.as_ref().is_some_and(|d| d.ssd.cntlid() == cntlid)).map(Owner::Dynamic)
    }

    /// Create a dynamic controller and start its firmware.
    fn create(&self) -> Option<Owner> {
        let ssd = Rc::new(self.primary.add_controller()?);
        let ix = ssd.cix;
        let mut v = self.dynamic.borrow_mut();
        let slot = match v.iter().position(Option::is_none) {
            Some(i) => i,
            None => {
                v.push(None);
                v.len() - 1
            }
        };
        let t = ssd.clone();
        self.new_tasks.borrow_mut().push((
            slot,
            Box::pin(async move {
                match t.firmware().await {}
            }),
        ));
        v[slot] = Some(Dyn { ssd, ix });
        let mut s = self.stats.get();
        s.created += 1;
        self.stats.set(s);
        Some(Owner::Dynamic(slot))
    }

    /// Is some live admin connection on the primary controller?
    fn primary_taken(&self) -> bool {
        #[allow(unused_mut)] // assigned only in builds with `tcp` or `rdma`
        let mut taken = false;
        #[cfg(feature = "tcp")]
        {
            taken |= self.tcp.borrow().iter().any(|c| !c.gone && c.admin && c.owner == Owner::Primary && !self.primary.tcp_is_closed(c.local));
        }
        #[cfg(feature = "rdma")]
        {
            taken |= self.rdma.borrow().iter().any(|c| !c.gone && c.admin && c.owner == Owner::Primary && !self.primary.rdma_qp_closed(c.local));
        }
        taken
    }

    fn owns_open_conn(&self, o: Owner) -> bool {
        let ssd = self.ctrl_of(o);
        #[allow(unused_mut)] // assigned only in builds with `tcp` or `rdma`
        let mut open = false;
        #[cfg(feature = "tcp")]
        {
            open |= self.tcp.borrow().iter().any(|c| !c.gone && c.owner == o && c.bound && !ssd.tcp_is_closed(c.local));
        }
        #[cfg(feature = "rdma")]
        {
            open |= self.rdma.borrow().iter().any(|c| !c.gone && c.owner == o && !ssd.rdma_qp_closed(c.local));
        }
        open
    }

    /// Destroy dynamic controllers whose connections are all closed.  Called by [`drive`](Self::drive) and after
    /// every port operation.
    pub fn reap(&self) {
        if self.busy.get() != 0 {
            return;
        }
        let n = self.dynamic.borrow().len();
        for i in 0..n {
            let ssd = match self.dynamic.borrow().get(i).and_then(|d| d.as_ref()) {
                Some(d) => d.ssd.clone(),
                None => continue,
            };
            // a Keep Alive Timer that ran out ends the association
            ssd.ka_poll();
            if ssd.nvme.ka.expirations() != 0 {
                #[cfg(feature = "tcp")]
                ssd.nvme.tcp.reset();
                #[cfg(feature = "rdma")]
                ssd.nvme.rdma.reset();
            }
            #[cfg(feature = "tcp")]
            ssd.tcp_check_reset();
            #[cfg(feature = "rdma")]
            ssd.rdma_check_reset();
            if self.owns_open_conn(Owner::Dynamic(i)) {
                continue;
            }
            let ix = self.dynamic.borrow()[i].as_ref().map_or(0, |d| d.ix);
            self.dynamic.borrow_mut()[i] = None;
            self.tasks.borrow_mut().retain(|(s, _)| *s != i);
            self.new_tasks.borrow_mut().retain(|(s, _)| *s != i);
            drop(ssd);
            self.primary.sub.remove_controller(ix);
            #[cfg(feature = "tcp")]
            self.tcp.borrow_mut().iter_mut().filter(|c| c.owner == Owner::Dynamic(i)).for_each(|c| c.gone = true);
            #[cfg(feature = "rdma")]
            self.rdma.borrow_mut().iter_mut().filter(|c| c.owner == Owner::Dynamic(i)).for_each(|c| c.gone = true);
            let mut s = self.stats.get();
            s.destroyed += 1;
            self.stats.set(s);
        }
    }

    /// Run `body` while the primary and all dynamic controllers' firmware run.  Controllers that appear while
    /// `body` runs are started; controllers whose associations ended are stopped.
    pub async fn drive<F: Future>(&self, body: F) -> F::Output {
        let mut body = core::pin::pin!(body);
        let mut fw = core::pin::pin!(self.primary.firmware());
        let mut tick = embassy_time::Timer::after_millis(REAP_MS);
        poll_fn(|cx| {
            loop {
                while Pin::new(&mut tick).poll(cx).is_ready() {
                    tick = embassy_time::Timer::after_millis(REAP_MS);
                }
                if let Poll::Ready(v) = body.as_mut().poll(cx) {
                    return Poll::Ready(v);
                }
                let _ = fw.as_mut().poll(cx);
                self.tasks.borrow_mut().append(&mut self.new_tasks.borrow_mut());
                {
                    let mut ts = self.tasks.borrow_mut();
                    for (_, t) in ts.iter_mut() {
                        let _ = t.as_mut().poll(cx);
                    }
                }
                self.reap();
                if self.new_tasks.borrow().is_empty() {
                    return Poll::Pending;
                }
            }
        })
        .await
    }

    // ---- TCP ----------------------------------------------------------------------------------------------

    /// A new TCP connection (accepted by the primary until its Connect says which controller it is for); `None` when the port or the
    /// primary has no free slot (refuse the connection).
    #[cfg(feature = "tcp")]
    #[must_use = "a refused connection must be closed by the caller"]
    pub fn tcp_accept(&self) -> Option<u16> {
        let mut v = self.tcp.borrow_mut();
        let slot = port_slot(&v)?;
        let local = self.primary.tcp_accept()?;
        Some(super::put_slot(&mut v, slot, PConn { owner: Owner::Primary, local, admin: false, bound: false, gone: false, freed: false, pre: Vec::new() }))
    }

    /// The controller a connection is on now and its connection id there (for `tcp_exec` and the like).
    #[cfg(feature = "tcp")]
    pub fn tcp_handle(&self, id: u16) -> Option<(Ctrl<'a>, u16)> {
        let (o, l) = self.tcp.borrow().get(id as usize).filter(|c| !c.gone).map(|c| (c.owner, c.local))?;
        Some((self.ctrl_of(o), l))
    }

    /// Push bytes into the connection.  Until its Connect is seen the port reads the PDUs itself.
    #[cfg(feature = "tcp")]
    pub async fn tcp_send(&self, id: u16, bytes: &[u8]) -> Result<(), TcpError> {
        self.busy.set(self.busy.get() + 1);
        let r = self.tcp_send_inner(id, bytes).await;
        self.busy.set(self.busy.get() - 1);
        self.reap();
        r
    }

    #[cfg(feature = "tcp")]
    async fn tcp_send_inner(&self, id: u16, bytes: &[u8]) -> Result<(), TcpError> {
        let (owner, local, bound) = {
            let v = self.tcp.borrow();
            let c = v.get(id as usize).ok_or(TcpError::NoSuchConn)?;
            if c.gone {
                return Err(TcpError::Closed);
            }
            (c.owner, c.local, c.bound)
        };
        if bound {
            return self.ctrl_of(owner).tcp_send(local, bytes).await;
        }
        self.tcp.borrow_mut()[id as usize].pre.extend_from_slice(bytes);
        loop {
            let pdu = {
                let mut v = self.tcp.borrow_mut();
                let pre = &mut v[id as usize].pre;
                if pre.len() < 8 {
                    return Ok(());
                }
                let plen = get_u32(pre, 4) as usize;
                if !(8..=4096 + 1024 + 256).contains(&plen) {
                    // not a PDU we can frame: the primary rejects it
                    core::mem::take(pre)
                } else if pre.len() < plen {
                    return Ok(());
                } else {
                    pre.drain(..plen).collect::<Vec<u8>>()
                }
            };
            let (owner, local) = {
                let v = self.tcp.borrow();
                (v[id as usize].owner, v[id as usize].local)
            };
            if let Some((qid, cntlid)) = connect_target(&pdu) {
                match self.route_tcp(id, qid, cntlid, &pdu) {
                    Some(()) => {}
                    None => continue, // answered with an error, the connection stays unbound
                }
                let (owner, local) = {
                    let v = self.tcp.borrow();
                    (v[id as usize].owner, v[id as usize].local)
                };
                self.tcp.borrow_mut()[id as usize].bound = true;
                let ctrl = self.ctrl_of(owner);
                ctrl.tcp_send(local, &pdu).await?;
                if owner != Owner::Primary && ctrl.tcp_conn_qid(local) == Some(0) {
                    Self::drop_default_queues(&ctrl).await;
                }
                // whatever followed the Connect in the same push
                let rest: Vec<u8> = core::mem::take(&mut self.tcp.borrow_mut()[id as usize].pre);
                if !rest.is_empty() {
                    ctrl.tcp_send(local, &rest).await?;
                }
                return Ok(());
            }
            self.ctrl_of(owner).tcp_send(local, &pdu).await?;
        }
    }

    /// Decide the controller for a Connect on TCP connection `id`; moves the connection there.  `None` = refused
    /// (the refusal has been queued on the connection).
    #[cfg(feature = "tcp")]
    fn route_tcp(&self, id: u16, qid: u16, cntlid: u16, pdu: &[u8]) -> Option<()> {
        let local = self.tcp.borrow()[id as usize].local;
        let target = if qid == 0 {
            if cntlid == 0xFFFF {
                if !self.primary_taken() {
                    Some(Owner::Primary)
                } else {
                    match self.create() {
                        Some(o) => Some(o),
                        None => {
                            let mut s = self.stats.get();
                            s.refused += 1;
                            self.stats.set(s);
                            self.primary.tcp_reject_connect(local, pdu, NvmeStatus::CONNECT_CONTROLLER_BUSY);
                            return None;
                        }
                    }
                }
            } else {
                self.owner_of_cntlid(cntlid).filter(|o| *o == Owner::Primary && !self.primary_taken())
            }
        } else {
            self.owner_of_cntlid(cntlid)
        };
        // an unknown controller: the primary answers (invalid parameters / sequence error)
        let target = target.unwrap_or(Owner::Primary);
        if target != Owner::Primary {
            // adopted first, released from the primary only once that worked: a full table refuses with nothing to undo
            let c = self.primary.tcp_conn(local).ok()?;
            let Some(new_local) = self.ctrl_of(target).tcp_adopt_conn(c) else {
                let mut s = self.stats.get();
                s.refused += 1;
                self.stats.set(s);
                self.primary.tcp_reject_connect(local, pdu, NvmeStatus::CONNECT_CONTROLLER_BUSY);
                return None;
            };
            self.primary.tcp_release_slot(local);
            let mut v = self.tcp.borrow_mut();
            v[id as usize].owner = target;
            v[id as usize].local = new_local;
        }
        self.tcp.borrow_mut()[id as usize].admin = qid == 0;
        Some(())
    }

    /// A new controller comes with the queue pairs the simulated PCIe host uses; a fabrics host creates its own.
    #[cfg_attr(not(feature = "tcp"), allow(dead_code))]
    async fn drop_default_queues(c: &Ssd) {
        for q in 1..=MAX_IO_QUEUES as u16 {
            let _ = c.delete_io_queue_pair(q).await;
        }
    }

    #[cfg(feature = "tcp")]
    pub async fn tcp_recv(&self, id: u16) -> Result<Vec<u8>, TcpError> {
        let (o, l) = self.tcp_handle(id).ok_or(TcpError::Closed)?;
        o.tcp_recv(l).await
    }

    #[cfg(feature = "tcp")]
    pub async fn tcp_close(&self, id: u16) -> Result<(), TcpError> {
        if let Some(c) = self.tcp.borrow_mut().get_mut(id as usize) {
            c.freed = true; // the host lets go of the id, whatever became of its controller
        }
        let (o, l) = self.tcp_handle(id).ok_or(TcpError::Closed)?;
        self.busy.set(self.busy.get() + 1);
        let r = o.tcp_close(l).await;
        self.busy.set(self.busy.get() - 1);
        drop(o);
        self.reap();
        r
    }

    #[cfg(feature = "tcp")]
    pub fn tcp_is_closed(&self, id: u16) -> bool {
        self.reap();
        self.tcp_handle(id).map_or(true, |(o, l)| o.tcp_is_closed(l))
    }

    #[cfg(feature = "host")]
    /// Initialize Connection handshake (the primary answers it whatever controller the connection ends up on).
    #[cfg(feature = "tcp")]
    pub async fn tcp_init(&self, id: u16, dg: Digests, maxr2t: u32) -> Result<(), TcpError> {
        let (o, l) = self.tcp_handle(id).ok_or(TcpError::NoSuchConn)?;
        o.tcp_init(l, dg, maxr2t).await
    }

    #[cfg(feature = "host")]
    /// Initiator helper: Connect `qid` on `id` naming controller `cntlid` (FFFFh for a new one on the admin queue).
    /// Returns the response; its `dw0` is the controller identifier.
    #[cfg(feature = "tcp")]
    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    pub async fn tcp_connect(&self, id: u16, qid: u16, cntlid: u16, sqsize: u16, kato: u32, hostnqn: &str, hostid: [u8; 16], dg: Digests) -> Result<TcpReply, TcpError> {
        let d = connect_data(hostid, cntlid, SUBNQN, hostnqn);
        self.tcp_send(id, &capsule(&sqe_connect(0, qid, sqsize, kato), &d, dg)).await?;
        let (o, l) = self.tcp_handle(id).ok_or(TcpError::NoSuchConn)?;
        let bytes = o.tcp_recv(l).await?;
        for p in parse_pdus(&bytes, dg).ok_or(TcpError::Protocol)? {
            match p {
                Pdu::Resp { dw0, dw1, sqid, status, .. } => return Ok(TcpReply { status, dw0, dw1, sqid, data: Vec::new(), r2ts: 0 }),
                Pdu::Term { fes, .. } => return Err(TcpError::Terminated(fes)),
                _ => {}
            }
        }
        Err(TcpError::NoResponse)
    }

    // ---- RDMA ---------------------------------------------------------------------------------------------

    /// CM connection request.  Returns the port's queue pair id and the CRQSIZE.
    #[cfg(feature = "rdma")]
    pub fn rdma_cm_connect(&self, req: &[u8]) -> Result<(u16, u16), RdmaError> {
        // the port has no room: refused before a controller is created for it or takes it
        let Some(slot) = port_slot(&self.rdma.borrow()) else { return Err(RdmaError::Rejected(CM_REJ_NO_RESOURCES)) };
        let (qid, cntlid) = if req.len() >= CM_REQ_LEN { (u16::from_le_bytes([req[2], req[3]]), u16::from_le_bytes([req[8], req[9]])) } else { (0, 0) };
        let owner = if qid == 0 && cntlid == 0xFFFF {
            if !self.primary_taken() {
                Owner::Primary
            } else {
                match self.create() {
                    Some(o) => o,
                    None => {
                        let mut s = self.stats.get();
                        s.refused += 1;
                        self.stats.set(s);
                        return Err(RdmaError::Rejected(CM_REJ_NO_RESOURCES));
                    }
                }
            }
        } else if qid == 0 {
            Owner::Primary
        } else {
            self.owner_of_cntlid(cntlid).unwrap_or(Owner::Primary)
        };
        let r = self.ctrl_of(owner).rdma_cm_connect(req);
        if owner != Owner::Primary && r.is_err() {
            self.reap();
        }
        let (local, crq) = r?;
        Ok((super::put_slot(&mut self.rdma.borrow_mut(), slot, PConn { owner, local, admin: qid == 0, bound: true, gone: false, freed: false, pre: Vec::new() }), crq))
    }

    /// The controller a queue pair is on and its id there.
    #[cfg(feature = "rdma")]
    pub fn rdma_handle(&self, id: u16) -> Option<(Ctrl<'a>, u16)> {
        let (o, l) = self.rdma.borrow().get(id as usize).filter(|c| !c.gone).map(|c| (c.owner, c.local))?;
        Some((self.ctrl_of(o), l))
    }

    #[cfg(feature = "rdma")]
    pub async fn rdma_disconnect(&self, id: u16) -> Result<(), RdmaError> {
        if let Some(c) = self.rdma.borrow_mut().get_mut(id as usize) {
            c.freed = true; // the host lets go of the id, whatever became of its controller
        }
        let (o, l) = self.rdma_handle(id).ok_or(RdmaError::NoSuchQp)?;
        self.busy.set(self.busy.get() + 1);
        let r = o.rdma_disconnect(l).await;
        self.busy.set(self.busy.get() - 1);
        drop(o);
        self.reap();
        r
    }

    #[cfg(feature = "host")]
    /// Initiator helper: CM connect plus Fabrics Connect for `qid`, naming `cntlid`.  Returns (queue pair id, the
    /// controller identifier the target answered with).
    #[cfg(feature = "rdma")]
    pub async fn rdma_open(&self, qid: u16, cntlid: u16, sqsize: u16, kato: u32, hostnqn: &str, hostid: [u8; 16]) -> Result<(u16, u16), RdmaError> {
        let (qp, _) = self.rdma_cm_connect(&rdma_cm_request(0, qid, sqsize + 1, sqsize + 1, cntlid))?;
        let (o, l) = self.rdma_handle(qp).ok_or(RdmaError::NoSuchQp)?;
        let d = connect_data(hostid, cntlid, SUBNQN, hostnqn);
        self.busy.set(self.busy.get() + 1);
        let r = o.rdma_exec(l, &sqe_connect(0, qid, sqsize, kato), &d).await;
        self.busy.set(self.busy.get() - 1);
        drop(o);
        let r = r?;
        if r.status != 0 {
            let _ = self.rdma_disconnect(qp).await;
            return Err(RdmaError::Rejected(r.status));
        }
        if qid == 0 && r.dw0 as u16 != self.primary.cntlid() {
            if let Some((o, _)) = self.rdma_handle(qp) {
                Self::drop_default_queues(&o).await;
            }
        }
        Ok((qp, r.dw0 as u16))
    }
}

/// `(qid, cntlid)` of a Fabrics Connect command capsule PDU with its data in the capsule.
#[cfg(feature = "tcp")]
fn connect_target(pdu: &[u8]) -> Option<(u16, u16)> {
    if pdu.len() < 72 || pdu[0] != PDU_CMD {
        return None;
    }
    let sqe = &pdu[8..72];
    if sqe[0] != OP_FABRICS || sqe[4] != FC_CONNECT {
        return None;
    }
    let pdo = pdu[3] as usize;
    if pdo == 0 || pdu.len() < pdo + 18 {
        return None;
    }
    Some((u16::from_le_bytes([sqe[42], sqe[43]]), u16::from_le_bytes([pdu[pdo + 16], pdu[pdo + 17]])))
}

/// A slot for a new connection in one of the port's tables: a freed one, or a new one up to the limit (`None`: refuse).
#[cfg(any(feature = "tcp", feature = "rdma"))]
fn port_slot(v: &[PConn]) -> Option<usize> {
    super::free_slot(v, |c| c.freed)
}

//! Submission and completion: SQ entries, the per-command-id completion signals, `execute*`.

use crate::config::*;
use crate::system::Ssd;
use crate::time::{now_ns, sleep_ns};
use crate::types::*;

impl Ssd {

    // ---- submission / completion --------------------------------------------

    /// Non-blocking submit on I/O queue pair 1 (exists at boot).
    pub fn submit(&self, op: Op, lba: u64, nblocks: u32, host_addr: u64) -> Result<Ticket, HostError> {
        self.submit_on(1, op, lba, nblocks, host_addr)
    }

    /// Non-blocking submit on I/O queue `qid`: build the SQ entry and ring the
    /// doorbell.  Fails with `NoSuchQueue` if the queue was never created (or
    /// was deleted by an admin command) and `QueueFull` at `size - 1` commands.
    pub fn submit_on(
        &self,
        qid: u16,
        op: Op,
        lba: u64,
        nblocks: u32,
        host_addr: u64,
    ) -> Result<Ticket, HostError> {
        self.submit_raw(qid, op, 1, lba, nblocks, host_addr, [0; 16])
    }

    /// Non-blocking submit on I/O queue `qid` to namespace `nsid`.
    pub fn submit_on_ns(&self, qid: u16, nsid: u32, op: Op, lba: u64, nblocks: u32, host_addr: u64) -> Result<Ticket, HostError> {
        self.submit_raw(qid, op, nsid, lba, nblocks, host_addr, [0; 16])
    }

    /// Non-blocking submit of a command with raw dwords (computational command
    /// sets): `nsid` selects the namespace, `cdw[n]` is command dword `n`.
    pub fn submit_cmd(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        cdw: [u32; 16],
        host_addr: u64,
    ) -> Result<Ticket, HostError> {
        self.submit_raw(qid, op, nsid, 0, 0, host_addr, cdw)
    }

    /// Submit and wait (retrying while the queue is full).
    pub async fn execute_cmd(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        cdw: [u32; 16],
        host_addr: u64,
    ) -> Result<Cqe, HostError> {
        loop {
            match self.submit_cmd(qid, op, nsid, cdw, host_addr) {
                Ok(t) => return Ok(self.wait(t).await),
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(e) => return Err(e),
            }
        }
    }

    #[allow(clippy::too_many_arguments)] // one argument per field of the NVMe command it builds
    pub(crate) fn submit_raw(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        lba: u64,
        nblocks: u32,
        host_addr: u64,
        cdw: [u32; 16],
    ) -> Result<Ticket, HostError> {
        self.submit_sqe(qid, op, nsid, lba, nblocks, host_addr, None, cdw)
    }

    /// Build the SQ entry; `prp2 = Some(..)` makes `host_addr` PRP1 (PRP mode).
    #[allow(clippy::too_many_arguments)] // one argument per field of the NVMe command it builds
    pub(crate) fn submit_sqe(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        lba: u64,
        nblocks: u32,
        host_addr: u64,
        prp2: Option<u64>,
        cdw: [u32; 16],
    ) -> Result<Ticket, HostError> {
        self.submit_sqe_x(qid, op, nsid, lba, nblocks, host_addr, prp2, cdw, false)
    }

    #[allow(clippy::too_many_arguments)] // the arguments are the fields of the wire format / command
    pub(crate) fn submit_sqe_x(
        &self,
        qid: u16,
        op: Op,
        nsid: u32,
        lba: u64,
        nblocks: u32,
        host_addr: u64,
        prp2: Option<u64>,
        cdw: [u32; 16],
        sgl: bool,
    ) -> Result<Ticket, HostError> {
        self.ka_poll();
        if !self.regs.operational() || self.nvme.mig.suspended() {
            return Err(HostError::NotReady);
        }
        {
            let sqs = self.nvme.sqs.borrow();
            let q = sqs.get(qid as usize).copied().unwrap_or_default();
            if qid == 0 || !q.exists {
                return Err(HostError::NoSuchQueue);
            }
            if q.outstanding as usize + 1 >= q.size as usize {
                return Err(HostError::QueueFull);
            }
        }
        if self.host.outstanding.get() >= QUEUE_DEPTH - 1 {
            return Err(HostError::QueueFull);
        }
        let cid = {
            let mut used = self.host.cid_used.borrow_mut();
            match used.iter().position(|u| !*u) {
                Some(c) => {
                    used[c] = true;
                    c
                }
                None => return Err(HostError::QueueFull),
            }
        };
        let sqe =
            Sqe {
            op,
            cid: cid as u16,
            qid,
            lba,
            nblocks,
            host_addr,
            prp2: prp2.unwrap_or(0),
            prp: prp2.is_some() && !sgl,
            sgl,
            nsid,
            cdw,
            submit_ns: now_ns(),
            fuse: self.host.next_fuse.take(),
        };
        self.nvme.arb.push(qid, sqe);
        self.nvme.sqs.borrow_mut()[qid as usize].outstanding += 1;
        self.host.cpl[cid].reset(); // drop any stale completion
        self.host.outstanding.set(self.host.outstanding.get() + 1);
        self.dbbuf_sq_submit(qid, cid as u16, false);
        self.ps_on_submit();
        Ok(Ticket(cid as u16))
    }

    /// Has the completion of `t` been delivered (and not yet taken by `wait`)?
    pub fn is_complete(&self, t: Ticket) -> bool {
        self.host.cpl[t.0 as usize].signaled()
    }

    /// Wait for a submitted command to complete.
    pub async fn wait(&self, t: Ticket) -> Cqe {
        let cqe = self.host.cpl[t.0 as usize].wait().await;
        self.dbbuf_cq_consume(t.0, false);
        self.host.cid_used.borrow_mut()[t.0 as usize] = false;
        self.host.outstanding.set(self.host.outstanding.get() - 1);
        self.ps_check_idle();
        self.host.last_lat.set(cqe.latency_ns);
        cqe
    }

    /// Submit on queue `qid` (retrying while it is full) and wait for completion.
    pub async fn execute_on(
        &self,
        qid: u16,
        op: Op,
        lba: u64,
        nblocks: u32,
        host_addr: u64,
    ) -> Result<Cqe, HostError> {
        loop {
            match self.submit_on(qid, op, lba, nblocks, host_addr) {
                Ok(t) => return Ok(self.wait(t).await),
                Err(HostError::QueueFull) => sleep_ns(1000).await,
                Err(e) => return Err(e),
            }
        }
    }

    /// `execute_on` queue 1.  If that queue was deleted, the command is
    /// rejected locally with `Status::InvalidField` (a real host could not
    /// even ring a doorbell for a deleted queue).
    pub async fn execute(&self, op: Op, lba: u64, nblocks: u32, host_addr: u64) -> Cqe {
        match self.execute_on(1, op, lba, nblocks, host_addr).await {
            Ok(c) => c,
            Err(_) => Cqe { cid: 0, status: Status::InvalidField, latency_ns: 0, result: 0 },
        }
    }

    pub fn host_outstanding(&self) -> usize {
        self.host.outstanding()
    }

    /// Latency of the most recently waited-for command.
    pub fn host_last_latency_ns(&self) -> u64 {
        self.host.last_lat.get()
    }
}

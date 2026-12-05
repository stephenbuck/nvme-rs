//! Further log pages: **09h** Endurance Group Information, **0Ah** Predictable Latency Per NVM Set, **0Bh** Predictable Latency
//! Event Aggregate, **0Ch** Asymmetric Namespace Access, **0Fh** Endurance Group Event Aggregate, **10h** Media Unit Status,
//! **11h** Supported Capacity Configuration List, **13h** MI Commands Supported and Effects, **14h** Command and Feature
//! Lockdown, **15h** Boot Partition, **16h** Rotational Media Information, **18h** Management Address List, **19h** Power
//! Measurement.  (0Eh LBA Status Information is in `lbastatus.rs`.)
//!
//! Every page is written in place into the PRP pool page that Get Log Page DMAs from: no heap allocation anywhere on the path
//! (`tests/logpages_tests.rs` counts allocations).  **LIDs, layouts and field offsets are from memory of the NVMe specification and
//! are unverified**; see `docs/LOGPAGES.md` for each page's layout and what is modelled.
//!
//! The drive has one endurance group (id 1) and one domain (id 1) holding everything, one NVM set (id 1), four ANA groups (`ana.rs`) and no rotating media, boot partitions, predictable latency or endurance group events, so the event aggregate
//! pages are empty lists and the per-set pages report "disabled".

use crate::config::*;
use crate::idlists::{DOMAIN_ID, ENDURANCE_GROUP_ID};
use crate::nvme::*;
use crate::system::Ssd;

pub const LID_ENDURANCE_GROUP_INFO: u8 = 0x09;
pub const LID_PREDICTABLE_LATENCY: u8 = 0x0A;
pub const LID_PREDICTABLE_LATENCY_EVENTS: u8 = 0x0B;
pub use crate::ana::{ANA_OPTIMIZED, LID_ANA};
/// The default ANA group.
pub const ANA_GROUP_ID: u32 = 1;
pub const LID_ENDURANCE_GROUP_EVENTS: u8 = 0x0F;
pub const LID_MEDIA_UNIT_STATUS: u8 = 0x10;
pub const LID_CAPACITY_CONFIGS: u8 = 0x11;
pub const LID_MI_COMMANDS: u8 = 0x13;
pub const LID_LOCKDOWN: u8 = 0x14;
pub const LID_BOOT_PARTITION: u8 = 0x15;
pub const LID_ROTATIONAL_MEDIA: u8 = 0x16;
pub const LID_MGMT_ADDRESS_LIST: u8 = 0x18;
pub const LID_POWER_MEASUREMENT: u8 = 0x25; // Base 2.3 (19h is reserved for the transports)
pub use crate::ana::{LID_REACH_ASSOC, LID_REACH_GROUP};

/// The one NVM set and the one ANA group.
pub const NVM_SET_ID: u16 = 1;
/// Management address types of the Management Address List.
pub const MAT_MCTP_EID: u8 = 2;
/// Capacity configuration the Supported Capacity Configuration List offers.
pub const CAPACITY_CONFIG_ID: u16 = 1;

/// Bytes of the lists that read back the whole page.
const FULL: usize = 4096;
const POWER_ENTRY: usize = 16;

/// LIDs of this module at `ver`, in ascending order, to `f`.
pub fn for_each_ext_lid(ver: NvmeVersion, f: &mut dyn FnMut(u8)) {
    for l in [LID_ENDURANCE_GROUP_INFO, LID_PREDICTABLE_LATENCY, LID_PREDICTABLE_LATENCY_EVENTS, LID_ANA] {
        f(l);
    }
    f(LID_ENDURANCE_GROUP_EVENTS);
    if ver >= NvmeVersion::V2_0 {
        f(LID_MEDIA_UNIT_STATUS);
        f(LID_CAPACITY_CONFIGS);
        if cfg!(feature = "mctp") {
            f(LID_MI_COMMANDS);
        }
        f(LID_LOCKDOWN);
        f(LID_BOOT_PARTITION);
    }
    if ver >= NvmeVersion::V2_1 {
        f(LID_ROTATIONAL_MEDIA);
        #[cfg(feature = "fdp")]
        crate::fdp::for_each_fdp_lid(f);
        if cfg!(feature = "mctp") {
            f(LID_MGMT_ADDRESS_LIST);
        }
        f(LID_POWER_MEASUREMENT);
        f(LID_REACH_GROUP);
        f(LID_REACH_ASSOC);
    }
}

#[must_use]
pub fn is_ext_lid(lid: u8, ver: NvmeVersion) -> bool {
    let mut r = false;
    for_each_ext_lid(ver, &mut |l| r |= l == lid);
    r
}

fn put_u128(b: &mut [u8], off: usize, v: u128) {
    b[off..off + 16].copy_from_slice(&v.to_le_bytes());
}

/// The log's Log Specific Identifier (CDW11 bits 31:16).
fn lsi(cmd: &AdminCmd) -> u16 {
    (cmd.cdw11 >> 16) as u16
}

impl Ssd {
    /// Does this LID need the SMART values (so the caller reads them before borrowing the page)?
    pub(crate) fn ext_log_needs_smart(lid: u8) -> bool {
        matches!(lid, LID_ENDURANCE_GROUP_INFO | LID_MEDIA_UNIT_STATUS)
    }

    /// Log page `lid` (one of [`for_each_ext_lid`]) into the zeroed page `o`; returns its length.
    pub(crate) fn ext_log_into(&self, lid: u8, cmd: &AdminCmd, smart: Option<&SmartInfo>, o: &mut [u8]) -> Result<usize, NvmeStatus> {
        let eg_ok = lsi(cmd) == ENDURANCE_GROUP_ID;
        Ok(match lid {
            LID_ENDURANCE_GROUP_INFO => {
                if !eg_ok {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                self.write_endurance_group_info(smart.ok_or(NvmeStatus::INVALID_FIELD)?, o)
            }
            LID_PREDICTABLE_LATENCY => {
                if lsi(cmd) != NVM_SET_ID {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                // Status 0: Predictable Latency Mode is not enabled for the set, so there is no window.  The rest is zero.
                put_u16(o, 8, NVM_SET_ID);
                512
            }
            // No events are ever raised: zero entries (a u64 count, then u16 ids)
            LID_PREDICTABLE_LATENCY_EVENTS | LID_ENDURANCE_GROUP_EVENTS => FULL,
            #[cfg(feature = "fdp")]
            crate::fdp::LID_FDP_CONFIGS..=crate::fdp::LID_FDP_EVENTS => self.fdp_log_into(lid, cmd, o)?,
            LID_ANA => self.ana_log_into(cmd.cdw10 >> 8 & 1 != 0, o),
            LID_REACH_GROUP => self.reach_group_log_into(o),
            LID_REACH_ASSOC => self.reach_assoc_log_into(o),
            LID_MEDIA_UNIT_STATUS => self.write_media_units(smart.ok_or(NvmeStatus::INVALID_FIELD)?, o),
            LID_CAPACITY_CONFIGS => {
                let d = lsi(cmd);
                if d != 0 && d != DOMAIN_ID {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                self.write_capacity_configs(o)
            }
            #[cfg(feature = "mctp")]
            LID_MI_COMMANDS => write_mi_commands(o),
            LID_LOCKDOWN => self.write_lockdown_log(o),
            LID_BOOT_PARTITION => {
                // Without the `bootpart` feature: BPINFO reads 0 (BPSZ 0, BRS 0, ABPID 0) and both partitions are empty.
                o[0] = LID_BOOT_PARTITION;
                #[cfg(feature = "bootpart")]
                put_u32(o, 4, self.nvme.bp.info());
                #[cfg(not(feature = "bootpart"))]
                put_u32(o, 4, 0); // BPINFO
                put_u64(o, 8, 0);
                put_u64(o, 16, 0);
                32
            }
            LID_ROTATIONAL_MEDIA => {
                if !eg_ok {
                    return Err(NvmeStatus::INVALID_FIELD);
                }
                // flash only: no spindles, no spin-ups, no head loads
                put_u16(o, 0, ENDURANCE_GROUP_ID);
                512
            }
            LID_MGMT_ADDRESS_LIST => self.write_mgmt_addresses(o),
            LID_POWER_MEASUREMENT => self.write_power_measurement(o),
            _ => return Err(NvmeStatus::INVALID_LOG_PAGE),
        })
    }

    /// 09h, 512 bytes.
    fn write_endurance_group_info(&self, s: &SmartInfo, o: &mut [u8]) -> usize {
        let total = LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64;
        let progs = self.ftl.summary().page_progs;
        o[0] = s.critical_warning & 0x0D; // spare below threshold, reliability degraded, read only
        o[3] = s.available_spare;
        o[4] = s.spare_threshold;
        o[5] = s.percentage_used;
        put_u16(o, 6, DOMAIN_ID);
        // lifetime: P/E cycles x user capacity, in units of 1000 x 512 bytes
        put_u128(o, 32, u128::from(PE_ENDURANCE) * u128::from(total) / (512 * 1000));
        put_u128(o, 48, u128::from(s.data_units_read));
        put_u128(o, 64, u128::from(s.data_units_written));
        put_u128(o, 80, (u128::from(progs) * PAGE_SIZE as u128 / 512).div_ceil(1000)); // media units written (flash programs)
        put_u128(o, 96, u128::from(s.host_read_cmds));
        put_u128(o, 112, u128::from(s.host_write_cmds));
        put_u128(o, 128, u128::from(s.media_errors));
        put_u128(o, 144, u128::from(s.error_log_entries));
        put_u128(o, 160, u128::from(total));
        put_u128(o, 176, u128::from(self.ns.free().0 * PAGE_SIZE as u64));
        512
    }

    /// 10h: one media unit per NAND channel.
    fn write_media_units(&self, s: &SmartInfo, o: &mut [u8]) -> usize {
        put_u16(o, 0, NUM_CHANNELS as u16); // number of media units
        put_u16(o, 2, NUM_CHANNELS as u16); // number of descriptors
        for ch in 0..NUM_CHANNELS {
            let d = 16 + 16 * ch;
            put_u16(o, d, ch as u16); // media unit identifier
            put_u16(o, d + 2, DOMAIN_ID);
            put_u16(o, d + 4, ENDURANCE_GROUP_ID);
            put_u16(o, d + 6, NVM_SET_ID);
            put_u16(o, d + 8, 100); // capacity adjustment factor, percent: no adjustment
            o[d + 10] = s.available_spare;
            o[d + 11] = s.percentage_used;
            o[d + 12] = 1; // one channel in the unit
            o[d + 13] = ch as u8; // its channel number
        }
        16 + 16 * NUM_CHANNELS
    }

    /// 11h: one capacity configuration, one endurance group, one NVM set.
    fn write_capacity_configs(&self, o: &mut [u8]) -> usize {
        let total = LOGICAL_BLOCKS as u64 * PAGE_SIZE as u64;
        let spare = (TOTAL_PAGES - LOGICAL_BLOCKS) as u64 * PAGE_SIZE as u64;
        o[0] = 1; // number of configurations
        put_u16(o, 16, CAPACITY_CONFIG_ID);
        put_u16(o, 18, 1); // one endurance group descriptor
        put_u128(o, 24, u128::from(total)); // domain capacity covered
        put_u16(o, 48, ENDURANCE_GROUP_ID);
        put_u16(o, 50, 1); // NVM sets in the group
        put_u128(o, 64, u128::from(total)); // endurance group capacity
        put_u128(o, 80, u128::from(spare)); // spare capacity
        put_u16(o, 96, NVM_SET_ID);
        put_u128(o, 112, u128::from(total)); // NVM set capacity
        128
    }

    /// 14h: header (number of entries), then 8-byte entries: scope, object, interface mask.
    fn write_lockdown_log(&self, o: &mut [u8]) -> usize {
        #[allow(unused_mut)] // not assigned when the lockdown feature is off
        let mut n = 0usize;
        #[cfg(feature = "lockdown")]
        self.nvme.lockdown.for_each(&mut |scp, ofi, m| {
            let at = 16 + 8 * n;
            if at + 8 <= o.len() {
                o[at] = scp;
                o[at + 1] = ofi;
                o[at + 2] = m;
                n += 1;
            }
        });
        put_u32(o, 0, n as u32);
        16 + 8 * n
    }

    /// 18h: header (count), then 64-byte entries: type, length, address.
    fn write_mgmt_addresses(&self, o: &mut [u8]) -> usize {
        #[allow(unused_mut)] // not assigned when the mctp feature is off
        let mut n = 0;
        #[cfg(feature = "mctp")]
        {
            let eid = self.mctp.eid();
            if eid != 0 {
                o[16] = MAT_MCTP_EID;
                o[17] = 1;
                o[18] = eid;
                n = 1;
            }
        }
        o[0] = n as u8;
        16 + 64 * n
    }

    /// 19h: header (entries, current state), then 16-byte entries per power state: state, flags, max power, modelled power, residency.
    ///
    /// The power is a model, not a measurement: the state's maximum when commands are in flight, a quarter of it otherwise.
    fn write_power_measurement(&self, o: &mut [u8]) -> usize {
        let st = self.power_stats();
        let busy = self.nvme_busy();
        o[0] = crate::power::PS_COUNT as u8;
        o[1] = st.state;
        for (i, d) in crate::power::POWER_STATES.iter().enumerate() {
            let at = 16 + POWER_ENTRY * i;
            let max_mw = u32::from(d.mp_cw) * 10;
            o[at] = i as u8;
            o[at + 1] = u8::from(i as u8 == st.state);
            put_u32(o, at + 4, max_mw);
            put_u32(o, at + 8, if i as u8 == st.state && !busy { max_mw / 4 } else { max_mw });
            put_u32(o, at + 12, (st.residency_ns[i] / 1_000_000).min(u64::from(u32::MAX)) as u32);
        }
        16 + POWER_ENTRY * crate::power::PS_COUNT
    }

    fn nvme_busy(&self) -> bool {
        self.fw.inflight.get() > 0
    }
}

/// 13h: a dword per MI command opcode (supported, and whether it changes the controller's configuration).
#[cfg(feature = "mctp")]
fn write_mi_commands(o: &mut [u8]) -> usize {
    use crate::mctp::*;
    for op in [MI_READ_DATA_STRUCTURE, MI_SUBSYSTEM_HEALTH, MI_CONTROLLER_HEALTH, MI_CONFIG_SET, MI_CONFIG_GET, MI_VPD_READ, MI_VPD_WRITE, MI_RESET, MI_SES_RECEIVE, MI_SES_SEND, MI_ENDPOINT_BUF_READ, MI_ENDPOINT_BUF_WRITE, MI_SHUTDOWN] {
        let ccc = matches!(op, MI_CONFIG_SET | MI_VPD_WRITE | MI_RESET | MI_SHUTDOWN);
        put_u32(o, 4 * op as usize, CE_CSUPP | if ccc { CE_CCC } else { 0 });
    }
    1024
}

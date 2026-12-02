//! MCTP endpoint and NVMe-MI.
//!
//! Run:  cargo test --release --features sim --test mctp_tests


use ssd_dma_fw_embassy::config::*;
use ssd_dma_fw_embassy::mctp::*;
use ssd_dma_fw_embassy::nvme::*;
use ssd_dma_fw_embassy::regs::*;
use ssd_dma_fw_embassy::{sim, Ssd};

mod common;
use common::run;

const BMC: u8 = 0x09;
const EP: u8 = 0x1D;

/// Give the endpoint its EID.
async fn assign(ssd: &Ssd) {
    let r = ssd.mctp_control_request(0, BMC, CTL_SET_EID, &[0, EP]).await.unwrap();
    assert_eq!(r[2], CC_SUCCESS);
}

fn admin(opcode: u8) -> AdminCmd {
    AdminCmd { opcode, ..Default::default() }
}

#[test]
fn crc32c_known_answer() {
    assert_eq!(crc32c(b"123456789"), 0xE306_9283);
    assert_eq!(crc32c(b""), 0);
}

#[test]
fn control_set_and_get_endpoint_id() {
    let ssd = Ssd::new();
    run(&ssd, async {
        // unassigned: the null destination reaches it
        let r = ssd.mctp_control_request(0, BMC, CTL_GET_EID, &[]).await.unwrap();
        assert_eq!(&r[..4], &[1, CTL_GET_EID, CC_SUCCESS, 0], "instance, command, completion code, EID 0");
        let r = ssd.mctp_control_request(0, BMC, CTL_SET_EID, &[0, EP]).await.unwrap();
        assert_eq!(&r[..6], &[1, CTL_SET_EID, CC_SUCCESS, 0, EP, 0]);
        assert_eq!(ssd.mctp.eid(), EP);
        let r = ssd.mctp_control_request(EP, BMC, CTL_GET_EID, &[]).await.unwrap();
        assert_eq!(r[3], EP);
        // a plain set of another EID is rejected, a force takes it
        let r = ssd.mctp_control_request(EP, BMC, CTL_SET_EID, &[0, 0x20]).await.unwrap();
        assert_eq!((r[2], r[3] >> 4 & 3, r[4]), (CC_SUCCESS, 1, EP), "rejected, EID unchanged");
        let r = ssd.mctp_control_request(0, BMC, CTL_SET_EID, &[1, 0x20]).await.unwrap(); // (the reply comes from the new EID)
        assert_eq!((r[2], r[3] >> 4 & 3, r[4]), (CC_SUCCESS, 0, 0x20));
        // invalid EIDs and operations, wrong length
        for bad in [[0u8, 3], [0, 0xFF], [0, 0], [2, 0x30]] {
            let r = ssd.mctp_control_request(0x20, BMC, CTL_SET_EID, &bad).await.unwrap();
            assert_eq!(r[2], CC_INVALID_DATA, "{bad:?}");
        }
        let r = ssd.mctp_control_request(0x20, BMC, CTL_SET_EID, &[0]).await.unwrap();
        assert_eq!(r[2], CC_INVALID_LENGTH);
        assert_eq!(ssd.mctp.eid(), 0x20);
    });
}

#[test]
fn control_queries() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let r = ssd.mctp_control_request(EP, BMC, CTL_GET_UUID, &[]).await.unwrap();
        assert_eq!((r[2], &r[3..19]), (CC_SUCCESS, &ENDPOINT_UUID[..]));
        let r = ssd.mctp_control_request(EP, BMC, CTL_GET_MSG_TYPES, &[]).await.unwrap();
        assert_eq!(&r[2..5], &[CC_SUCCESS, 1, MSG_NVME_MI]);
        let r = ssd.mctp_control_request(EP, BMC, CTL_GET_VERSION, &[MSG_NVME_MI]).await.unwrap();
        assert_eq!((r[2], r[3]), (CC_SUCCESS, 1));
        let r = ssd.mctp_control_request(EP, BMC, CTL_GET_VERSION, &[0xFF]).await.unwrap();
        assert_eq!((r[2], r[3]), (CC_SUCCESS, 1));
        let r = ssd.mctp_control_request(EP, BMC, CTL_GET_VERSION, &[0x01]).await.unwrap();
        assert_eq!(r[2], CC_MSG_TYPE_UNSUPPORTED, "PLDM is not supported");
        let r = ssd.mctp_control_request(EP, BMC, 0x77, &[]).await.unwrap();
        assert_eq!(r[2], CC_UNSUPPORTED_CMD);
    });
}

#[test]
fn packets_for_somebody_else_or_malformed_are_dropped() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let d0 = ssd.mctp.dropped.get();
        // wrong destination
        assert!(ssd.mctp_control_request(0x30, BMC, CTL_GET_EID, &[]).await.is_none());
        // a response (TO = 0) is not for us
        ssd.mctp_deliver(&[1, EP, BMC, 0xC0 | 1, MSG_CONTROL, 0x80 | 1, CTL_GET_EID]).await;
        // wrong header version, too short
        ssd.mctp_deliver(&[2, EP, BMC, 0xC8 | 1, 0, 0x80, 0x02]).await;
        ssd.mctp_deliver(&[1, EP, BMC]).await;
        // message type we do not serve (PLDM)
        ssd.mctp_deliver(&[1, EP, BMC, 0xC8 | 1, 0x01, 0, 0]).await;
        // no SOM and nothing in progress
        ssd.mctp_deliver(&[1, EP, BMC, 0x48 | 1, 0, 0x80, 0x02]).await;
        assert_eq!(ssd.mctp.dropped.get() - d0, 6);
        assert!(ssd.mctp_poll().is_none());
    });
}

#[test]
fn responses_carry_the_request_tag_with_to_cleared_and_swapped_addresses() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        ssd.mctp_deliver(&[1, EP, BMC, 0xC8 | 5, MSG_CONTROL, 0x80 | 7, CTL_GET_EID]).await;
        let p = ssd.mctp_poll().unwrap();
        assert_eq!((p[0], p[1], p[2]), (1, BMC, EP));
        assert_eq!(p[3], 0xC0 | 5, "SOM, EOM, seq 0, TO = 0, tag 5");
        assert_eq!((p[4], p[5]), (MSG_CONTROL, 7), "instance id echoed, request bit clear");
    });
}

#[test]
fn reassembly_of_requests_and_out_of_sequence_packets() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        // a 200 byte VPD write in 64 byte packets
        let vpd = vec![0x5A; 100];
        let r = ssd.mi_cmd(EP, BMC, MI_VPD_WRITE, 10, 100, &vpd).await.unwrap();
        assert_eq!(r.0, MIS_SUCCESS);
        let r = ssd.mi_cmd(EP, BMC, MI_VPD_READ, 10, 100, &[]).await.unwrap();
        assert_eq!(r.2, vpd);
        // a packet with the wrong sequence number kills the message: no response
        let msg = Ssd::mi_frame(NMIMT_MI_COMMAND, &{
            let mut b = vec![MI_VPD_WRITE, 0, 0, 0];
            b.extend_from_slice(&0u32.to_le_bytes());
            b.extend_from_slice(&100u32.to_le_bytes());
            b.extend_from_slice(&[1u8; 100]);
            b
        });
        let d0 = ssd.mctp.dropped.get();
        let chunk = |i: usize| msg[i * 64..((i + 1) * 64).min(msg.len())].to_vec();
        let mk = |i: usize, f: u8, seq: u8, last: bool| {
            let mut p = vec![1, EP, BMC, f | seq << 4 | 8 | 3 | if last { 0x40 } else { 0 }];
            p.extend(chunk(i));
            p
        };
        ssd.mctp_deliver(&mk(0, 0x80, 0, false)).await;
        ssd.mctp_deliver(&mk(1, 0, 2, true)).await; // should be 1
        assert!(ssd.mctp_poll().is_none());
        assert!(ssd.mctp.dropped.get() > d0);
        // two messages from different tags are assembled side by side
        let a = Ssd::mi_frame(NMIMT_MI_COMMAND, &[MI_VPD_READ, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0]);
        let b = Ssd::mi_frame(NMIMT_MI_COMMAND, &[MI_VPD_READ, 0, 0, 0, 8, 0, 0, 0, 4, 0, 0, 0]);
        let (a1, a2) = a.split_at(a.len() / 2);
        let (b1, b2) = b.split_at(b.len() / 2);
        let pk = |tag: u8, som: bool, eom: bool, seq: u8, d: &[u8]| {
            let mut p = vec![1, EP, BMC, (som as u8) << 7 | (eom as u8) << 6 | seq << 4 | 8 | tag];
            p.extend_from_slice(d);
            p
        };
        for p in [pk(1, true, false, 0, a1), pk(2, true, false, 0, b1), pk(2, false, true, 1, b2), pk(1, false, true, 1, a2)] {
            ssd.mctp_deliver(&p).await;
        }
        let (p1, p2) = (ssd.mctp_poll().unwrap(), ssd.mctp_poll().unwrap());
        assert_eq!((p1[3] & 7, p2[3] & 7), (2, 1), "answered in the order they completed");
    });
}

#[test]
fn mi_messages_need_a_valid_crc_and_the_ic_bit() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let mut m = Ssd::mi_frame(NMIMT_MI_COMMAND, &[MI_VPD_READ, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0]);
        assert!(ssd.mi_exchange(EP, BMC, 64, &m).await.is_some());
        let last = m.len() - 1;
        m[last] ^= 1;
        assert!(ssd.mi_exchange(EP, BMC, 64, &m).await.is_none());
        assert_eq!(ssd.mctp.crc_errors.get(), 1);
        let mut m = Ssd::mi_frame(NMIMT_MI_COMMAND, &[MI_VPD_READ, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0]);
        m[0] &= 0x7F; // IC clear
        assert!(ssd.mi_exchange(EP, BMC, 64, &m).await.is_none());
    });
}

#[test]
fn read_data_structures() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let ds = |t: u8| (t as u32) << 24;
        let (st, resp, d) = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_SUBSYSTEM_INFO), 0, &[]).await.unwrap();
        assert_eq!((st, resp[0] as usize, d.len(), d[0], d[1]), (MIS_SUCCESS, 32, 32, 0, 1));
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_PORT_INFO), 0, &[]).await.unwrap();
        assert_eq!((d[0], u16::from_le_bytes([d[2], d[3]])), (1, 64), "PCIe port, MCTP unit 64");
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_CONTROLLER_LIST), 0, &[]).await.unwrap();
        assert_eq!(d, vec![1, 0, 0, 0]);
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_CONTROLLER_INFO), 0, &[]).await.unwrap();
        assert_eq!(d.len(), 32);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_CONTROLLER_INFO) | 1, 0, &[]).await.unwrap().0, MIS_INVALID_PARAMETER, "no controller 1");
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_COMMAND_LIST), 0, &[]).await.unwrap();
        let n = d[0] as usize;
        let pairs: Vec<(u8, u8)> = (0..n).map(|i| (d[1 + 2 * i], d[2 + 2 * i])).collect();
        assert!(pairs.contains(&(NMIMT_MI_COMMAND, MI_VPD_WRITE)) && pairs.contains(&(NMIMT_ADMIN, OP_IDENTIFY)));
        assert!(!pairs.contains(&(NMIMT_ADMIN, OP_CREATE_IOSQ)));
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(0x77), 0, &[]).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(0), 0, &[1, 2]).await.unwrap().0, MIS_INVALID_COMMAND_SIZE);
        assert_eq!(ssd.mi_cmd(EP, BMC, 0x55, 0, 0, &[]).await.unwrap().0, MIS_INVALID_OPCODE);
    });
}

#[test]
fn health_status_polls_follow_the_drive() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let (st, _, d) = ssd.mi_cmd(EP, BMC, MI_SUBSYSTEM_HEALTH, 0, 0, &[]).await.unwrap();
        assert_eq!((st, d.len()), (MIS_SUCCESS, 8));
        assert_ne!(d[0] & 4, 0, "drive functional");
        assert_eq!(d[1], 0, "no critical warning");
        assert_eq!(d[3], 0, "no life used");
        assert_eq!(d[4] & 1, 1, "controller ready");
        let t0 = d[2] as i32;
        assert!((20..60).contains(&t0), "{t0} C");
        ssd.nvme_set_temperature(Some(TEMP_CRIT_K + 5));
        let hb = ssd.host_alloc(PAGE_SIZE);
        ssd.host_fill(hb, PAGE_SIZE, 1);
        assert_eq!(ssd.write(0, 1, hb).await, ssd_dma_fw_embassy::Status::Success); // the health check runs on completions
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SUBSYSTEM_HEALTH, 0, 0, &[]).await.unwrap();
        assert_eq!(d[2] as i32, TEMP_CRIT_K as i32 + 5 - 273);
        assert_ne!(d[1] & 2, 0, "temperature critical warning");
        // below zero: two's complement
        ssd.nvme_set_temperature(Some(263));
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SUBSYSTEM_HEALTH, 0, 0, &[]).await.unwrap();
        assert_eq!(d[2] as i8, -10);
        // controller health
        ssd.nvme_set_temperature(Some(310));
        let (st, resp, d) = ssd.mi_cmd(EP, BMC, MI_CONTROLLER_HEALTH, 0, 0, &[]).await.unwrap();
        assert_eq!((st, resp[0], d.len()), (MIS_SUCCESS, 16, 16));
        assert_eq!(u16::from_le_bytes([d[4], d[5]]), 310);
        assert_eq!(u16::from_le_bytes([d[2], d[3]]) & 1, 1, "CSTS.RDY");
    });
}

#[test]
fn configuration_get_and_set() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let (st, r, _) = ssd.mi_cmd(EP, BMC, MI_CONFIG_GET, CFG_MCTP_TU_SIZE as u32, 0, &[]).await.unwrap();
        assert_eq!((st, r[0]), (MIS_SUCCESS, 64));
        for bad in [32u32, 2000, 0] {
            assert_eq!(ssd.mi_cmd(EP, BMC, MI_CONFIG_SET, CFG_MCTP_TU_SIZE as u32, bad, &[]).await.unwrap().0, MIS_INVALID_PARAMETER, "{bad}");
        }
        let (st, r, _) = ssd.mi_cmd(EP, BMC, MI_CONFIG_SET, CFG_MCTP_TU_SIZE as u32, 256, &[]).await.unwrap();
        assert_eq!((st, r[0], r[1]), (MIS_SUCCESS, 0, 1));
        // a response now travels in 256 byte packets: Identify (4096 bytes + header) is 17 packets instead of 65
        let mut b = vec![0u8; 64];
        b[0] = OP_IDENTIFY;
        b[28..32].copy_from_slice(&4096u32.to_le_bytes());
        b[40..44].copy_from_slice(&(CNS_CONTROLLER as u32).to_le_bytes());
        let m = Ssd::mi_frame(NMIMT_ADMIN, &b);
        for p in {
            let mut v = Vec::new();
            for i in 0..m.len().div_ceil(64) {
                let part = &m[i * 64..((i + 1) * 64).min(m.len())];
                let mut p = vec![1, EP, BMC, ((i == 0) as u8 * 0x80) | ((i == m.len().div_ceil(64) - 1) as u8 * 0x40) | ((i & 3) as u8) << 4 | 8 | 2];
                p.extend_from_slice(part);
                v.push(p);
            }
            v
        } {
            ssd.mctp_deliver(&p).await;
        }
        let mut n = 0;
        while let Some(p) = ssd.mctp_poll() {
            assert!(p.len() - 4 <= 256);
            n += 1;
        }
        assert!((17..=18).contains(&n), "{n} packets");
        // packets longer than the unit are refused
        let d0 = ssd.mctp.dropped.get();
        let mut p = vec![1, EP, BMC, 0xC8 | 1, MSG_CONTROL, 0x81, CTL_GET_EID];
        p.extend(vec![0u8; 300]);
        ssd.mctp_deliver(&p).await;
        assert_eq!(ssd.mctp.dropped.get(), d0 + 1);
        // health status change mask
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_CONFIG_SET, CFG_HEALTH_STATUS_CHANGE as u32, 0x0102_0304, &[]).await.unwrap().1, [4, 3, 2]);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_CONFIG_GET, CFG_HEALTH_STATUS_CHANGE as u32, 0, &[]).await.unwrap().1, [4, 3, 2]);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_CONFIG_GET, 1, 0, &[]).await.unwrap().0, MIS_INVALID_PARAMETER, "SMBus frequency: not a thing here");
    });
}

#[test]
fn vpd_read_write() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let (st, r, d) = ssd.mi_cmd(EP, BMC, MI_VPD_READ, 0, 24, &[]).await.unwrap();
        assert_eq!((st, r[0], &d[..7]), (MIS_SUCCESS, 24, &b"EMBASSY"[..]));
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_VPD_WRITE, 250, 4, b"abcd").await.unwrap().0, MIS_SUCCESS);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_VPD_READ, 250, 4, &[]).await.unwrap().2, b"abcd");
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_VPD_READ, 250, 7, &[]).await.unwrap().0, MIS_INVALID_PARAMETER, "past the end");
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_VPD_WRITE, 0, 4, b"ab").await.unwrap().0, MIS_INVALID_INPUT_SIZE, "data does not match the length");
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_VPD_READ, 0, 4, b"ab").await.unwrap().0, MIS_INVALID_COMMAND_SIZE);
    });
}

#[test]
fn admin_commands_through_mi() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        // Identify Controller: the data matches what the host sees
        let mut c = admin(OP_IDENTIFY);
        c.cdw10 = CNS_CONTROLLER as u32;
        let (st, dw0, dw3, d) = ssd.mi_admin_cmd(EP, BMC, &c, 4096, &[]).await.unwrap();
        assert_eq!((st, dw0, dw3 >> 17), (MIS_SUCCESS, 0, 0));
        assert_eq!(d.len(), 4096);
        let host = ssd.identify_controller().await.unwrap();
        assert_eq!(u32::from_le_bytes(d[80..84].try_into().unwrap()), host.ver);
        // a log page and a feature
        let mut c = admin(OP_GET_LOG_PAGE);
        c.nsid = NSID_ALL;
        c.cdw10 = LID_SMART as u32 | (127 << 16);
        let (st, _, _, d) = ssd.mi_admin_cmd(EP, BMC, &c, 512, &[]).await.unwrap();
        assert_eq!((st, d.len()), (MIS_SUCCESS, 512));
        let mut c = admin(OP_GET_FEATURES);
        c.cdw10 = FID_TEMP_THRESHOLD as u32;
        let (_, dw0, dw3, _) = ssd.mi_admin_cmd(EP, BMC, &c, 0, &[]).await.unwrap();
        assert_eq!(dw3 >> 17, 0);
        assert_ne!(dw0, 0);
        // an NVMe error status comes back in the CQE, with MI status success
        let mut c = admin(OP_IDENTIFY);
        c.cdw10 = 0x77;
        let (st, _, dw3, d) = ssd.mi_admin_cmd(EP, BMC, &c, 4096, &[]).await.unwrap();
        assert_eq!(st, MIS_SUCCESS);
        assert_eq!(dw3 >> 16, NvmeStatus::INVALID_FIELD.field() as u32, "status word in bits 31:16 with the phase bit clear, DNR kept");
        assert!(d.is_empty(), "no data on failure");
        // data towards the drive: Set Features timestamp
        let mut c = admin(OP_SET_FEATURES);
        c.cdw10 = ssd_dma_fw_embassy::timestamp::FID_TIMESTAMP as u32;
        let ts = 1_700_000_000_000u64.to_le_bytes();
        let (st, _, dw3, _) = ssd.mi_admin_cmd(EP, BMC, &c, 8, &ts[..8]).await.unwrap();
        assert_eq!((st, dw3 >> 17), (MIS_SUCCESS, 0));
        assert!(ssd.get_timestamp().await.unwrap().ms >= 1_700_000_000_000 & 0xFFFF_FFFF_FFFF);
        // not allowed over MI, wrong controller, too much data
        let c = admin(OP_CREATE_IOSQ);
        assert_eq!(ssd.mi_admin_cmd(EP, BMC, &c, 0, &[]).await.unwrap().0, MIS_INVALID_OPCODE);
        let c = admin(OP_ABORT);
        assert_eq!(ssd.mi_admin_cmd(EP, BMC, &c, 0, &[]).await.unwrap().0, MIS_INVALID_OPCODE);
        let c = admin(OP_IDENTIFY);
        assert_eq!(ssd.mi_admin_cmd(EP, BMC, &c, 8192, &[]).await.unwrap().0, MIS_INVALID_PARAMETER);
        let mut b = vec![0u8; 64];
        b[0] = OP_IDENTIFY;
        b[2] = 1; // controller 1
        assert_eq!(ssd.mi_exchange(EP, BMC, 64, &Ssd::mi_frame(NMIMT_ADMIN, &b)).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_exchange(EP, BMC, 64, &Ssd::mi_frame(NMIMT_ADMIN, &b[..40])).await.unwrap().0, MIS_INVALID_COMMAND_SIZE);
    });
}

#[test]
fn the_management_path_works_while_the_controller_is_disabled() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        assert_eq!(ssd.ctrl_disable().await, Ok(()));
        // the host's own admin path is closed ...
        assert_eq!(ssd.admin(AdminCmd { opcode: OP_IDENTIFY, ..Default::default() }).await.status, NvmeStatus::INTERNAL_ERROR);
        // ... the management one is not
        let mut c = admin(OP_IDENTIFY);
        c.cdw10 = CNS_CONTROLLER as u32;
        let (st, _, dw3, d) = ssd.mi_admin_cmd(EP, BMC, &c, 4096, &[]).await.unwrap();
        assert_eq!((st, dw3 >> 17, d.len()), (MIS_SUCCESS, 0, 4096));
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SUBSYSTEM_HEALTH, 0, 0, &[]).await.unwrap();
        assert_eq!(d[4] & 1, 0, "CSTS.RDY is 0");
        // and the EID survives
        assert_eq!(ssd.mctp.eid(), EP);
    });
}

#[test]
fn mi_reset_is_a_subsystem_reset() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_RESET, 5, 0, &[]).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.reg_read32(REG_CSTS) & 0x10, 0);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_RESET, 0, 0, &[]).await.unwrap().0, MIS_SUCCESS);
        assert_ne!(ssd.reg_read32(REG_CSTS) & 0x10, 0, "NSSRO");
    });
}

#[test]
fn unsupported_mi_message_types_get_no_answer() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        // control primitive and a response-flagged message
        let m = Ssd::mi_frame(0, &[0, 0, 0, 0, 0, 0, 0, 0]);
        assert!(ssd.mi_exchange(EP, BMC, 64, &m).await.is_none());
        let mut m = Ssd::mi_frame(NMIMT_MI_COMMAND, &[MI_VPD_READ, 0, 0, 0, 0, 0, 0, 0, 4, 0, 0, 0]);
        m[1] |= 0x80;
        let n = m.len() - 4;
        let c = crc32c(&m[..n]);
        m[n..].copy_from_slice(&c.to_le_bytes());
        assert!(ssd.mi_exchange(EP, BMC, 64, &m).await.is_none());
    });
}

#[test]
fn a_message_of_many_packets_wraps_the_two_bit_sequence_number() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        // the largest VPD write: 5 packets, so the sequence goes 0 1 2 3 0
        let vpd: Vec<u8> = (0..256u32).map(|i| (i * 7) as u8).collect();
        let r = ssd.mi_cmd(EP, BMC, MI_VPD_WRITE, 0, 256, &vpd).await.unwrap();
        assert_eq!(r.0, MIS_SUCCESS);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_VPD_READ, 0, 256, &[]).await.unwrap().2, vpd);
    });
}

#[test]
fn an_endless_message_is_cut_off_at_the_size_limit() {
    let ssd = Ssd::new();
    run(&ssd, async {
        assign(&ssd).await;
        let d0 = ssd.mctp.dropped.get();
        let mut body = vec![0u8; 64];
        body[..3].copy_from_slice(&[MSG_CONTROL, 0x80 | 1, CTL_GET_EID]);
        let pk = |som: bool, eom: bool, seq: u8| {
            let mut p = vec![1, EP, BMC, (som as u8) << 7 | (eom as u8) << 6 | seq << 4 | 8 | 1];
            p.extend_from_slice(&body);
            p
        };
        let n = MAX_MSG / 64 + 4;
        for k in 0..n {
            ssd.mctp_deliver(&pk(k == 0, false, (k % 4) as u8)).await;
        }
        ssd.mctp_deliver(&pk(false, true, (n % 4) as u8)).await;
        assert!(ssd.mctp_poll().is_none(), "the oversized message is not answered");
        assert!(ssd.mctp.dropped.get() > d0);
        // the endpoint is fine afterwards
        assert!(ssd.mctp_control_request(EP, BMC, CTL_GET_EID, &[]).await.is_some());
    });
}

// ---- SES, Management Endpoint Buffer, Shutdown, and the admin NVMe-MI Send / Receive ------------------

fn ctl(select: bool, ident: bool, fault: bool) -> Vec<u8> {
    // Enclosure Control page: header (8), overall control (4), the slot's element control (4)
    let mut d = vec![SES_PAGE_STATUS, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0, 0];
    d.extend_from_slice(&[if select { 0x80 } else { 0 }, 0, (ident as u8) << 1, (fault as u8) << 5]);
    d
}

#[test]
fn ses_pages_and_the_slot_indications() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        assign(&ssd).await;
        let (st, l3, d) = ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, SES_PAGE_SUPPORTED as u32, 64, &[]).await.unwrap();
        assert_eq!(st, MIS_SUCCESS);
        assert_eq!(&d[..], &[SES_PAGE_SUPPORTED, 0, 0, 3, 0, 1, 2]);
        assert_eq!(l3[0] as usize, d.len());
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, SES_PAGE_CONFIG as u32, 64, &[]).await.unwrap();
        assert_eq!(d[0], SES_PAGE_CONFIG);
        assert_eq!(u16::from_be_bytes([d[2], d[3]]) as usize, d.len() - 4);
        assert_eq!(&d[d.len() - 4..d.len() - 2], &[SES_ELEM_ARRAY_SLOT, 1]);
        // status: OK, nothing requested
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, SES_PAGE_STATUS as u32, 64, &[]).await.unwrap();
        assert_eq!(d.len(), 16);
        assert_eq!((d[12], d[14], d[15]), (1, 0, 0));
        // the allocation length truncates
        let (_, l3, d) = ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, SES_PAGE_STATUS as u32, 6, &[]).await.unwrap();
        assert_eq!((d.len(), l3[0]), (6, 6));
        // control: without SELECT nothing happens, with it the requests are latched
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_SEND, SES_PAGE_STATUS as u32, 0, &ctl(false, true, true)).await.unwrap().0, MIS_SUCCESS);
        assert_eq!(ssd.ses_indications(), (false, false));
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_SEND, SES_PAGE_STATUS as u32, 0, &ctl(true, true, false)).await.unwrap().0, MIS_SUCCESS);
        assert_eq!(ssd.ses_indications(), (true, false));
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, SES_PAGE_STATUS as u32, 64, &[]).await.unwrap();
        assert_eq!((d[14], d[15]), (2, 0), "ident requested");
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_SEND, SES_PAGE_STATUS as u32, 0, &ctl(true, false, true)).await.unwrap().0, MIS_SUCCESS);
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, SES_PAGE_STATUS as u32, 64, &[]).await.unwrap();
        assert_eq!((d[14], d[15]), (0, 0x20), "fault requested, ident cleared");
        // errors
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, 0x55, 64, &[]).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_RECEIVE, 0, 64, &[1]).await.unwrap().0, MIS_INVALID_COMMAND_SIZE);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_SEND, SES_PAGE_CONFIG as u32, 0, &ctl(true, true, true)).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SES_SEND, SES_PAGE_STATUS as u32, 0, &[0; 15]).await.unwrap().0, MIS_INVALID_INPUT_SIZE);
    }));
}

#[test]
fn management_endpoint_buffer_reads_back_what_was_written() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        assign(&ssd).await;
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_READ, 0, 8, &[]).await.unwrap();
        assert_eq!(d, vec![0u8; 8]);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_WRITE, 100, 4, &[1, 2, 3, 4]).await.unwrap().0, MIS_SUCCESS);
        let (st, l3, d) = ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_READ, 99, 6, &[]).await.unwrap();
        assert_eq!((st, l3[0], &d[..]), (MIS_SUCCESS, 6, &[0u8, 1, 2, 3, 4, 0][..]));
        // the last byte fits, one more does not
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_WRITE, EP_BUF_SIZE as u32 - 1, 1, &[9]).await.unwrap().0, MIS_SUCCESS);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_WRITE, EP_BUF_SIZE as u32 - 1, 2, &[9, 9]).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_READ, EP_BUF_SIZE as u32, 1, &[]).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_WRITE, 0, 4, &[1, 2, 3]).await.unwrap().0, MIS_INVALID_INPUT_SIZE);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_ENDPOINT_BUF_READ, 0, 4, &[1]).await.unwrap().0, MIS_INVALID_COMMAND_SIZE);
    }));
}

#[test]
fn mi_shutdown_notifies_the_controller() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        assign(&ssd).await;
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SHUTDOWN, 7, 0, &[]).await.unwrap().0, MIS_INVALID_PARAMETER);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SHUTDOWN, 0, 0, &[1]).await.unwrap().0, MIS_INVALID_COMMAND_SIZE);
        assert_eq!(ssd.mi_cmd(EP, BMC, MI_SHUTDOWN, 0, 0, &[]).await.unwrap().0, MIS_SUCCESS);
        // CSTS.SHST goes to "complete"
        loop {
            if (ssd.reg_read32(REG_CSTS) >> CSTS_SHST_SHIFT) & 3 == 2 {
                break;
            }
            embassy_time::Timer::after_micros(500).await;
        }
    }));
}

#[test]
fn the_command_list_names_the_new_commands() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        assign(&ssd).await;
        let ds = |t: u8| (t as u32) << 24;
        let (_, _, d) = ssd.mi_cmd(EP, BMC, MI_READ_DATA_STRUCTURE, ds(DS_COMMAND_LIST), 0, &[]).await.unwrap();
        let n = d[0] as usize;
        let pairs: Vec<(u8, u8)> = (0..n).map(|i| (d[1 + 2 * i], d[2 + 2 * i])).collect();
        for o in [MI_SES_RECEIVE, MI_SES_SEND, MI_ENDPOINT_BUF_READ, MI_ENDPOINT_BUF_WRITE, MI_SHUTDOWN] {
            assert!(pairs.contains(&(NMIMT_MI_COMMAND, o)), "{o:#x}");
        }
    }));
}

/// NVMe-MI Send through the admin queue; returns the completion status.
async fn mi_send(ssd: &Ssd, op: u8, dw0: u32, dw1: u32, data: &[u8]) -> NvmeStatus {
    let buf = ssd.admin_host_buf();
    ssd.host_copy_in(buf, data);
    let cmd = AdminCmd { opcode: OP_NVME_MI_SEND, prp1: buf, cdw10: dw0, cdw11: dw1, cdw12: op as u32 | (NMIMT_MI_COMMAND as u32) << 8, cdw13: data.len() as u32, ..Default::default() };
    ssd.admin(cmd).await.status
}

/// NVMe-MI Receive: (status, completion dword 0, data of up to `cap` bytes).
async fn mi_recv(ssd: &Ssd, cap: usize) -> (NvmeStatus, u32, Vec<u8>) {
    let buf = ssd.admin_host_buf();
    ssd.host_fill(buf, 4096, 0);
    let c = ssd.admin(AdminCmd { opcode: OP_NVME_MI_RECEIVE, prp1: buf, cdw13: cap as u32, ..Default::default() }).await;
    (c.status, c.dw0, ssd.host_copy_out(buf, cap))
}

#[test]
fn nvme_mi_send_and_receive_tunnel_a_command_through_the_admin_queue() {
    let ssd = Ssd::new();
    sim::run(ssd.drive(async {
        // nothing waiting
        assert_eq!(mi_recv(&ssd, 16).await.0, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        // endpoint buffer write, then read back through the same path
        assert_eq!(mi_send(&ssd, MI_ENDPOINT_BUF_WRITE, 10, 3, &[7, 8, 9]).await, NvmeStatus::SUCCESS);
        let (s, dw0, d) = mi_recv(&ssd, 16).await;
        assert_eq!((s, dw0 & 0xFF, dw0 >> 8, d.len()), (NvmeStatus::SUCCESS, MIS_SUCCESS as u32, 0, 16));
        assert_eq!(mi_send(&ssd, MI_ENDPOINT_BUF_READ, 9, 5, &[]).await, NvmeStatus::SUCCESS);
        let (s, dw0, d) = mi_recv(&ssd, 5).await;
        assert_eq!((s, dw0 & 0xFF, dw0 >> 8), (NvmeStatus::SUCCESS, MIS_SUCCESS as u32, 5));
        assert_eq!(d, vec![0, 7, 8, 9, 0]);
        // a response is taken once
        assert_eq!(mi_recv(&ssd, 5).await.0, NvmeStatus::COMMAND_SEQUENCE_ERROR);
        // an MI error comes back as the MI status, not as a failed admin command
        assert_eq!(mi_send(&ssd, MI_ENDPOINT_BUF_READ, 9999, 5, &[]).await, NvmeStatus::SUCCESS);
        assert_eq!(mi_recv(&ssd, 0).await.1 & 0xFF, MIS_INVALID_PARAMETER as u32);
        // the receive buffer limits what is copied but not the reported length
        assert_eq!(mi_send(&ssd, MI_VPD_READ, 0, 24, &[]).await, NvmeStatus::SUCCESS);
        let (_, dw0, d) = mi_recv(&ssd, 8).await;
        assert_eq!(dw0 >> 8, 24);
        assert_eq!(&d[..], b"EMBASSY ");
        // SES works the same way
        assert_eq!(mi_send(&ssd, MI_SES_SEND, SES_PAGE_STATUS as u32, 0, &ctl(true, true, false)).await, NvmeStatus::SUCCESS);
        assert_eq!(mi_recv(&ssd, 0).await.1 & 0xFF, MIS_SUCCESS as u32);
        assert_eq!(ssd.ses_indications(), (true, false));
        // only NVMe-MI commands, not admin ones, can be tunnelled
        let buf = ssd.admin_host_buf();
        let bad = AdminCmd { opcode: OP_NVME_MI_SEND, prp1: buf, cdw12: MI_VPD_READ as u32 | 2 << 8, ..Default::default() };
        assert_eq!(ssd.admin(bad).await.status, NvmeStatus::INVALID_FIELD);
        // OACS bit 6
        assert_ne!(ssd.identify_controller().await.unwrap().oacs & 0x40, 0);
    }));
}

//! Status text: every status the firmware returns has a name, shared command specific codes name each meaning, and the
//! error log's status field decodes back.  The shell prints statuses with this text.
//!
//! Run:  cargo test --release --features sim --test status_text_tests

use nvme_rs::{NvmeStatus, Status, StatusSet};

/// Every `NvmeStatus` constant (generated from src/controller/nvme.rs: add a new one here and a name to `STATUS_NAMES`).
const ALL: &[(&str, NvmeStatus)] = &[
        ("SUCCESS", NvmeStatus::SUCCESS),
        ("INVALID_OPCODE", NvmeStatus::INVALID_OPCODE),
        ("INVALID_FIELD", NvmeStatus::INVALID_FIELD),
        ("NAMESPACE_WRITE_PROTECTED", NvmeStatus::NAMESPACE_WRITE_PROTECTED),
        ("ABORTED_PREEMPT", NvmeStatus::ABORTED_PREEMPT),
        ("RESERVATION_CONFLICT", NvmeStatus::RESERVATION_CONFLICT),
        ("ACCESS_DENIED", NvmeStatus::ACCESS_DENIED),
        ("FAILED_FUSED", NvmeStatus::FAILED_FUSED),
        ("MISSING_FUSED", NvmeStatus::MISSING_FUSED),
        ("DEALLOCATED_OR_UNWRITTEN", NvmeStatus::DEALLOCATED_OR_UNWRITTEN),
        ("DATA_TRANSFER_ERROR", NvmeStatus::DATA_TRANSFER_ERROR),
        ("INTERNAL_ERROR", NvmeStatus::INTERNAL_ERROR),
        ("PRP_OFFSET_INVALID", NvmeStatus::PRP_OFFSET_INVALID),
        ("INVALID_IO_COMMAND_SET", NvmeStatus::INVALID_IO_COMMAND_SET),
        ("ABORT_REQUESTED", NvmeStatus::ABORT_REQUESTED),
        ("SANITIZE_IN_PROGRESS", NvmeStatus::SANITIZE_IN_PROGRESS),
        ("INVALID_NAMESPACE", NvmeStatus::INVALID_NAMESPACE),
        ("LOCKDOWN_PROHIBITED", NvmeStatus::LOCKDOWN_PROHIBITED),
        ("LBA_OUT_OF_RANGE", NvmeStatus::LBA_OUT_OF_RANGE),
        ("CAPACITY_EXCEEDED", NvmeStatus::CAPACITY_EXCEEDED),
        ("ZNS_INVALID_ZONE_OPERATION", NvmeStatus::ZNS_INVALID_ZONE_OPERATION),
        ("ZONE_BOUNDARY_ERROR", NvmeStatus::ZONE_BOUNDARY_ERROR),
        ("ZONE_IS_FULL", NvmeStatus::ZONE_IS_FULL),
        ("ZONE_IS_READ_ONLY", NvmeStatus::ZONE_IS_READ_ONLY),
        ("ZONE_IS_OFFLINE", NvmeStatus::ZONE_IS_OFFLINE),
        ("ZONE_INVALID_WRITE", NvmeStatus::ZONE_INVALID_WRITE),
        ("TOO_MANY_ACTIVE_ZONES", NvmeStatus::TOO_MANY_ACTIVE_ZONES),
        ("TOO_MANY_OPEN_ZONES", NvmeStatus::TOO_MANY_OPEN_ZONES),
        ("INVALID_ZONE_STATE_TRANSITION", NvmeStatus::INVALID_ZONE_STATE_TRANSITION),
        ("KV_INVALID_VALUE_SIZE", NvmeStatus::KV_INVALID_VALUE_SIZE),
        ("KV_INVALID_KEY_SIZE", NvmeStatus::KV_INVALID_KEY_SIZE),
        ("KV_KEY_DOES_NOT_EXIST", NvmeStatus::KV_KEY_DOES_NOT_EXIST),
        ("KV_UNRECOVERED_ERROR", NvmeStatus::KV_UNRECOVERED_ERROR),
        ("KV_KEY_EXISTS", NvmeStatus::KV_KEY_EXISTS),
        ("CQ_INVALID", NvmeStatus::CQ_INVALID),
        ("INVALID_QID", NvmeStatus::INVALID_QID),
        ("INVALID_QSIZE", NvmeStatus::INVALID_QSIZE),
        ("AER_LIMIT", NvmeStatus::AER_LIMIT),
        ("INVALID_LOG_PAGE", NvmeStatus::INVALID_LOG_PAGE),
        ("INVALID_FORMAT", NvmeStatus::INVALID_FORMAT),
        ("INVALID_QUEUE_DELETION", NvmeStatus::INVALID_QUEUE_DELETION),
        ("SGL_SEGMENT_DESCRIPTOR_INVALID", NvmeStatus::SGL_SEGMENT_DESCRIPTOR_INVALID),
        ("SGL_DESCRIPTOR_COUNT_INVALID", NvmeStatus::SGL_DESCRIPTOR_COUNT_INVALID),
        ("SGL_DATA_LENGTH_INVALID", NvmeStatus::SGL_DATA_LENGTH_INVALID),
        ("SGL_DESCRIPTOR_TYPE_INVALID", NvmeStatus::SGL_DESCRIPTOR_TYPE_INVALID),
        ("TRANSIENT_TRANSPORT_ERROR", NvmeStatus::TRANSIENT_TRANSPORT_ERROR),
        ("CONNECT_INCOMPATIBLE_FORMAT", NvmeStatus::CONNECT_INCOMPATIBLE_FORMAT),
        ("CONNECT_CONTROLLER_BUSY", NvmeStatus::CONNECT_CONTROLLER_BUSY),
        ("CONNECT_INVALID_PARAMETERS", NvmeStatus::CONNECT_INVALID_PARAMETERS),
        ("CONNECT_INVALID_HOST", NvmeStatus::CONNECT_INVALID_HOST),
        ("AUTH_REQUIRED", NvmeStatus::AUTH_REQUIRED),
        ("COMMAND_SEQUENCE_ERROR", NvmeStatus::COMMAND_SEQUENCE_ERROR),
        ("INVALID_CONTROLLER_ID", NvmeStatus::INVALID_CONTROLLER_ID),
        ("ANA_PERSISTENT_LOSS", NvmeStatus::ANA_PERSISTENT_LOSS),
        ("ANA_INACCESSIBLE", NvmeStatus::ANA_INACCESSIBLE),
        ("ANA_TRANSITION", NvmeStatus::ANA_TRANSITION),
        ("ANA_GROUP_ID_INVALID", NvmeStatus::ANA_GROUP_ID_INVALID),
        ("INVALID_SECONDARY_STATE", NvmeStatus::INVALID_SECONDARY_STATE),
        ("INVALID_NUM_RESOURCES", NvmeStatus::INVALID_NUM_RESOURCES),
        ("INVALID_RESOURCE_ID", NvmeStatus::INVALID_RESOURCE_ID),
        ("FW_INVALID_SLOT", NvmeStatus::FW_INVALID_SLOT),
        ("FW_INVALID_IMAGE", NvmeStatus::FW_INVALID_IMAGE),
        ("FW_ACT_REQUIRES_CONVENTIONAL_RESET", NvmeStatus::FW_ACT_REQUIRES_CONVENTIONAL_RESET),
        ("FW_ACT_REQUIRES_NSSR", NvmeStatus::FW_ACT_REQUIRES_NSSR),
        ("FW_ACT_REQUIRES_CTRL_RESET", NvmeStatus::FW_ACT_REQUIRES_CTRL_RESET),
        ("FW_ACT_MAX_TIME_VIOLATION", NvmeStatus::FW_ACT_MAX_TIME_VIOLATION),
        ("FW_ACTIVATION_PROHIBITED", NvmeStatus::FW_ACTIVATION_PROHIBITED),
        ("OVERLAPPING_RANGE", NvmeStatus::OVERLAPPING_RANGE),
        ("SELF_TEST_IN_PROGRESS", NvmeStatus::SELF_TEST_IN_PROGRESS),
        ("COMMAND_SIZE_LIMIT_EXCEEDED", NvmeStatus::COMMAND_SIZE_LIMIT_EXCEEDED),
        ("INCOMPATIBLE_NS_OR_FORMAT", NvmeStatus::INCOMPATIBLE_NS_OR_FORMAT),
        ("OVERLAPPING_IO_RANGE", NvmeStatus::OVERLAPPING_IO_RANGE),
        ("NAMESPACE_NOT_REACHABLE", NvmeStatus::NAMESPACE_NOT_REACHABLE),
        ("INSUFFICIENT_PROGRAM_RESOURCES", NvmeStatus::INSUFFICIENT_PROGRAM_RESOURCES),
        ("INVALID_MEMORY_NAMESPACE", NvmeStatus::INVALID_MEMORY_NAMESPACE),
        ("INVALID_MEMORY_RANGE_SET", NvmeStatus::INVALID_MEMORY_RANGE_SET),
        ("INVALID_MEMORY_RANGE_SET_ID", NvmeStatus::INVALID_MEMORY_RANGE_SET_ID),
        ("INVALID_PROGRAM_DATA", NvmeStatus::INVALID_PROGRAM_DATA),
        ("INVALID_PROGRAM_INDEX", NvmeStatus::INVALID_PROGRAM_INDEX),
        ("INVALID_PROGRAM_TYPE", NvmeStatus::INVALID_PROGRAM_TYPE),
        ("MAX_MEMORY_RANGES_EXCEEDED", NvmeStatus::MAX_MEMORY_RANGES_EXCEEDED),
        ("MAX_MEMORY_RANGE_SETS_EXCEEDED", NvmeStatus::MAX_MEMORY_RANGE_SETS_EXCEEDED),
        ("MAX_PROGRAMS_ACTIVATED", NvmeStatus::MAX_PROGRAMS_ACTIVATED),
        ("MAX_PROGRAM_BYTES_EXCEEDED", NvmeStatus::MAX_PROGRAM_BYTES_EXCEEDED),
        ("MEMORY_RANGE_SET_IN_USE", NvmeStatus::MEMORY_RANGE_SET_IN_USE),
        ("NO_PROGRAM", NvmeStatus::NO_PROGRAM),
        ("OVERLAPPING_MEMORY_RANGES", NvmeStatus::OVERLAPPING_MEMORY_RANGES),
        ("PROGRAM_NOT_ACTIVATED", NvmeStatus::PROGRAM_NOT_ACTIVATED),
        ("PROGRAM_IN_USE", NvmeStatus::PROGRAM_IN_USE),
        ("PROGRAM_INDEX_NOT_DOWNLOADABLE", NvmeStatus::PROGRAM_INDEX_NOT_DOWNLOADABLE),
        ("PROGRAM_TOO_BIG", NvmeStatus::PROGRAM_TOO_BIG),
        ("FEATURE_NOT_SAVEABLE", NvmeStatus::FEATURE_NOT_SAVEABLE),
        ("COMPARE_FAILURE", NvmeStatus::COMPARE_FAILURE),
        ("E2E_GUARD_ERROR", NvmeStatus::E2E_GUARD_ERROR),
        ("E2E_APP_TAG_ERROR", NvmeStatus::E2E_APP_TAG_ERROR),
        ("E2E_REF_TAG_ERROR", NvmeStatus::E2E_REF_TAG_ERROR),
        ("NS_INSUFFICIENT_CAPACITY", NvmeStatus::NS_INSUFFICIENT_CAPACITY),
        ("NS_ID_UNAVAILABLE", NvmeStatus::NS_ID_UNAVAILABLE),
        ("NS_ALREADY_ATTACHED", NvmeStatus::NS_ALREADY_ATTACHED),
        ("NS_IS_PRIVATE", NvmeStatus::NS_IS_PRIVATE),
        ("NS_NOT_ATTACHED", NvmeStatus::NS_NOT_ATTACHED),
        ("THIN_PROVISIONING_NOT_SUPPORTED", NvmeStatus::THIN_PROVISIONING_NOT_SUPPORTED),
        ("CONTROLLER_LIST_INVALID", NvmeStatus::CONTROLLER_LIST_INVALID),
        ("WRITE_FAULT", NvmeStatus::WRITE_FAULT),
        ("UNRECOVERED_READ", NvmeStatus::UNRECOVERED_READ),
];

#[test]
fn every_status_constant_has_a_name() {
    for (n, s) in ALL {
        let t = s.to_string();
        assert!(!t.starts_with("unknown status") && !t.starts_with("command specific status"), "{n} has no name: {t}");
        assert!(s.is_success() || t.contains(&format!("SC {:02X}h", s.sc)), "{n}: {t}"); // `Success` alone carries no code
    }
}

#[test]
fn text_shows_name_and_code() {
    assert_eq!(NvmeStatus::SUCCESS.to_string(), "Success");
    assert_eq!(NvmeStatus::INVALID_NAMESPACE.to_string(), "Invalid Namespace or Format (SCT 0, SC 0Bh, DNR)");
    assert_eq!(NvmeStatus::ANA_TRANSITION.to_string(), "Asymmetric Access Transition (SCT 3, SC 03h)", "no DNR: retryable");
    assert_eq!(NvmeStatus { sct: 0, sc: 0x7E, dnr: false }.to_string(), "unknown status (SCT 0, SC 7Eh)");
    assert_eq!(NvmeStatus { sct: 1, sc: 0xF0, dnr: true }.to_string(), "command specific status (SCT 1, SC F0h, DNR)");
    assert_eq!(NvmeStatus::INVALID_LOG_PAGE.name(), Some("Invalid Log Page"));
}

#[test]
fn shared_command_specific_codes_need_the_set() {
    // 1/87h is KV Key Does Not Exist and (computational storage / SLM) Overlapping I/O Range
    let s = NvmeStatus::KV_KEY_DOES_NOT_EXIST;
    assert_eq!(s, NvmeStatus::OVERLAPPING_IO_RANGE);
    assert_eq!(s.name(), None);
    assert_eq!(s.to_string(), "KV Key Does Not Exist / Overlapping I/O Range (SCT 1, SC 87h, DNR)");
    assert_eq!(s.text_in(StatusSet::Kv).to_string(), "KV Key Does Not Exist (SCT 1, SC 87h, DNR)");
    assert_eq!(s.name_in(StatusSet::Compute), Some("Overlapping I/O Range"));
    // 1/91h: fabrics Authentication Required, computational Maximum Memory Ranges Exceeded
    assert_eq!(NvmeStatus::AUTH_REQUIRED.name_in(StatusSet::Fabrics), Some("Authentication Required"));
    assert_eq!(NvmeStatus::AUTH_REQUIRED.name_in(StatusSet::Compute), Some("Maximum Memory Ranges Exceeded"));
    // a set with no name for the code falls back to every meaning; codes of one meaning ignore the set
    assert!(s.text_in(StatusSet::Zns).to_string().starts_with("KV Key Does Not Exist / Overlapping I/O Range"));
    assert_eq!(NvmeStatus::KV_KEY_EXISTS.name(), Some("KV Key Exists"));
    assert_eq!(NvmeStatus::INVALID_FIELD.name_in(StatusSet::Kv), Some("Invalid Field in Command"));
}

#[test]
fn status_field_round_trips() {
    for (n, s) in ALL {
        assert_eq!(NvmeStatus::from_field(s.field()), *s, "{n}");
        assert_eq!(NvmeStatus::from_field(s.field() | 1), *s, "{n}: the phase bit is ignored");
    }
    assert_eq!(NvmeStatus::from_field(0x830e), NvmeStatus::KV_KEY_DOES_NOT_EXIST);
}

#[test]
fn io_status_prints_as_its_nvme_status() {
    for s in [Status::Success, Status::InvalidField, Status::MediaError, Status::DmaError, Status::NoSpace, Status::SanitizeInProgress, Status::Other(NvmeStatus::ZONE_IS_FULL)] {
        assert_eq!(s.to_string(), s.to_nvme().to_string());
    }
    assert_eq!(Status::MediaError.to_string(), "Unrecovered Read Error (SCT 2, SC 81h, DNR)");
}

//! Compile-time configuration: geometry, timing, reliability, firmware limits.
//!
//! Edit the constants to emulate a different drive class.  All times are in
//! nanoseconds of *virtual* time (see [`crate::sim`]).

// ---- NAND geometry --------------------------------------------------------
//
// Size sets (cargo features `size-tiny` for the RP2040 / RP2350 without PSRAM, `size-psram` for a board with a few MiB of RAM, docs/RP2040.md): the geometry,
// the queue and context counts and the transfer size below follow the feature; the default is the full-size model.
pub const NUM_CHANNELS: usize = if cfg!(feature = "size-tiny") || cfg!(feature = "size-psram") { 1 } else { 2 }; // independent NAND buses
pub const DIES_PER_CHANNEL: usize = if cfg!(feature = "size-tiny") { 1 } else { 2 }; // dies sharing one bus (interleaving)
pub const BLOCKS_PER_DIE: usize = if cfg!(feature = "size-tiny") { 16 } else { 32 };
pub const PAGES_PER_BLOCK: usize = if cfg!(feature = "size-tiny") || cfg!(feature = "size-psram") { 16 } else { 64 };
pub const PAGE_SIZE: usize = 4096; // bytes; also the logical block (LBA) size

/// Planes per die (cargo features `planes-2`, `planes-4`; docs/PLANES.md).  Plane `p` of a die holds the blocks whose number within the die is `p` modulo `PLANES`.
/// Planes of one die work independently (each has its own page register), so up to `PLANES` operations on a die overlap; the FTL spreads writes over
/// every (die, plane) pair, a *lane*.  One plane is the original single-plane model.
pub const PLANES: usize = if cfg!(feature = "planes-4") { 4 } else if cfg!(feature = "planes-2") { 2 } else { 1 };
#[cfg(all(feature = "planes-2", feature = "planes-4"))]
compile_error!("features `planes-2` and `planes-4` are mutually exclusive");
const _: () = assert!(BLOCKS_PER_DIE % PLANES == 0, "BLOCKS_PER_DIE must be a multiple of PLANES");

pub const NUM_DIES: usize = NUM_CHANNELS * DIES_PER_CHANNEL;
/// (die, plane) pairs: the units the FTL stripes writes over.
pub const NUM_LANES: usize = NUM_DIES * PLANES;
pub const TOTAL_BLOCKS: usize = NUM_DIES * BLOCKS_PER_DIE;
pub const TOTAL_PAGES: usize = TOTAL_BLOCKS * PAGES_PER_BLOCK;

/// FTL metadata on flash (checkpoint + journal, `hw/ftl/meta.rs`).  Off for the tiny geometry: its 16 blocks have no room for meta blocks, it
/// mounts by scanning every programmed page and does not keep TRIMs across a power loss.
pub const FTL_META: bool = !cfg!(feature = "size-tiny");
/// Page programs between two checkpoints: bounds the pages a mount has to scan.
pub const CKPT_INTERVAL_PAGES: u32 = if cfg!(feature = "size-psram") { 128 } else { 1024 };

pub const OP_PERCENT: usize = 25; // over-provisioning: % of raw space hidden
pub const INITIAL_BAD_BLOCKS: usize = if cfg!(feature = "size-tiny") { 0 } else { 2 }; // factory-marked bad blocks
/// Number of host-visible logical blocks (LBAs).
/// (The zoned namespace lives in hidden LBAs of the same flash and is taken out of this figure, so the share of the flash that can ever be
/// mapped stays `100 - OP_PERCENT` %.)
pub const LOGICAL_BLOCKS: usize = TOTAL_PAGES * (100 - OP_PERCENT) / 100 - ZNS_PAGES;
/// First hidden LBA: the zoned namespace (`ZNS_PAGES`, `cmdset/zns/persist.rs`).
pub const ZNS_LBA_BASE: usize = LOGICAL_BLOCKS;
/// LBAs the FTL maps: the host-visible ones, then the hidden ones.
pub const FTL_LBAS: usize = LOGICAL_BLOCKS + ZNS_PAGES;
const _: () = assert!(LOGICAL_BLOCKS > TOTAL_PAGES / 4, "the hidden zones take too much of the flash: lower ZNS_ZONES");

/// A modelled delay: `ns` with the `timing-model` feature, 0 without it (functional timers do not use this).
pub const fn model(ns: u64) -> u64 {
    if cfg!(feature = "timing-model") {
        ns
    } else {
        0
    }
}

// ---- NAND / bus timing (ns) -----------------------------------------------
// Calibration profiles (cargo features `profile-970pro`, `profile-zn540`; docs/PROFILES.md): figures taken from NVMeVirt's published presets, from memory,
// and applied here as amortised per-page values (this model has no one-shot or lock-step multi-plane programs; independent planes are the `planes-2` / `planes-4` features).  Not measured against real drives.
#[cfg(all(feature = "profile-970pro", feature = "profile-zn540"))]
compile_error!("features `profile-970pro` and `profile-zn540` are mutually exclusive");
pub const T_READ_NS: u64 = model(if cfg!(feature = "profile-970pro") { 35_760 } else { 50_000 }); // tR:    array -> page register
pub const T_PROG_NS: u64 = model(if cfg!(feature = "profile-970pro") { 23_125 } else if cfg!(feature = "profile-zn540") { 23_375 } else { 400_000 }); // tPROG: page register -> array (amortised per page in the profiles)
pub const T_ERASE_NS: u64 = model(3_000_000); // tBERS: block erase
pub const CHANNEL_MBPS: u32 = if cfg!(feature = "profile-970pro") { 800 } else if cfg!(feature = "profile-zn540") { 450 } else { 400 }; // NAND bus speed (MB/s, 1 MB = 1e6 B)
pub const ECC_DECODE_NS: u64 = model(2_000); // LDPC/BCH decode per attempt

// ---- Host link / DMA engine timing -----------------------------------------
pub const HOST_LINK_MBPS: u32 = if cfg!(feature = "profile-970pro") { 3360 } else if cfg!(feature = "profile-zn540") { 3050 } else { 3500 }; // ~PCIe Gen3 x4 usable bandwidth
pub const DMA_SETUP_NS: u64 = model(400); // per transfer-chain start-up
pub const DMA_DESC_NS: u64 = model(80); // per descriptor fetch/decode

// ---- Controller firmware timing (ns) ---------------------------------------
pub const DOORBELL_NS: u64 = model(1_000); // host doorbell -> firmware notices
pub const FW_FETCH_NS: u64 = model(1_500); // parse/dispatch one command (1 core)
pub const FW_COMPLETE_NS: u64 = model(800); // build CQE + raise interrupt
pub const BUF_HIT_NS: u64 = model(500); // serve read from write buffer (DRAM)
pub const TRIM_PER_LBA_NS: u64 = model(100);
pub const BG_POLL_NS: u64 = 50_000; // background task poll when host busy

// ---- Reliability model -----------------------------------------------------
pub const PE_ENDURANCE: u32 = 3000; // P/E cycles before a block dies
pub const ECC_T: u32 = 8; // correctable bit errors per page
pub const ECC_REFRESH_BITS: u32 = 6; // corrected >= this => schedule refresh
pub const READ_RETRY_MAX: u32 = 3; // extra sense attempts (Vref shifts)
pub const RBER_BASE_MILLI: u32 = 200; // mean raw bit errors x1000, fresh page
pub const RBER_SLOPE_MILLI: u32 = 2; // extra mean errors x1000 per P/E cycle

// ---- FTL policy ------------------------------------------------------------
/// GC streams are striped over all dies, so one relocation can open up to
/// `NUM_DIES` new blocks at once; the blocking-GC reserve must cover that.
pub const GC_FREE_MIN: usize = NUM_DIES + 2; // foreground (blocking) GC when free <=
pub const GC_FREE_HIGH: usize = 2 * NUM_DIES + 4; // background GC below this
pub const WL_DELTA: u32 = 50; // static WL when erase-count spread >=
pub const WL_ERASE_INTERVAL: u32 = 8; // min block erases between two WL moves

// ---- Firmware queues / buffers ---------------------------------------------
pub const QUEUE_DEPTH: usize = if cfg!(feature = "size-tiny") { 8 } else { 32 }; // SQ/CQ entries (power of two)
pub const SSD_NUM_CTX: usize = if cfg!(feature = "size-tiny") { 2 } else if cfg!(feature = "size-psram") { 4 } else { 8 }; // max commands executing concurrently (at most 8: the worker task pool)
/// Most pages of the NVM staging pool one I/O command stages its data in: the configurable maximum transfer of an NVM command.
pub const NVM_STAGE_MAX_PAGES: usize = if cfg!(feature = "size-tiny") { 4 } else if cfg!(feature = "size-psram") { 8 } else { 16 };
/// NVM staging pool: controller DRAM pages shared by the running I/O commands, each taking a run of adjacent pages sized to its
/// data (at most [`NVM_STAGE_MAX_PAGES`]) for as long as it runs.  The default lets every worker hold a full-size run at once;
/// fewer pages make large commands wait for each other.
pub const NVM_STAGE_POOL_PAGES: usize = SSD_NUM_CTX * NVM_STAGE_MAX_PAGES;
pub const MAX_XFER_BLOCKS: usize = NVM_STAGE_MAX_PAGES; // max LBAs per READ/WRITE command (a power of two: MDTS)
const _: () = assert!(MAX_XFER_BLOCKS.is_power_of_two() && NVM_STAGE_MAX_PAGES <= NVM_STAGE_POOL_PAGES);
pub const WRITE_BUF_SLOTS: usize = SSD_NUM_CTX * MAX_XFER_BLOCKS; // DRAM write cache

// ---- Bus address map seen by the DMA engine --------------------------------
pub const HOST_MEM_BASE: u64 = 0x1_0000_0000; // host system memory window
pub const HOST_MEM_SIZE: usize = if cfg!(feature = "size-tiny") { 128 * 1024 } else if cfg!(feature = "size-psram") { 1024 * 1024 } else { 4 * 1024 * 1024 };
/// Controller memory buffer (feature `cmb`): size in bytes and the bandwidth of the on-device path to it (MB/s).
pub const CMB_SIZE: usize = 256 * 1024;
pub const CMB_MBPS: u32 = 12_000;
pub const DEV_DRAM_BASE: u64 = 0x8000_0000; // controller DRAM (staging buffers)

// ---- Firmware update ---------------------------------------------------------
pub const FW_SLOTS: usize = 3; // firmware slots (FRMW bits 3:1)
pub const FW_IMAGE_MAX: usize = 1024 * 1024; // largest firmware image (download area, and size of each NOR image slot)
pub const FW_FWUG: u8 = 1; // download granularity in 4 KiB units (Identify FWUG)
pub const FW_ACTIVATE_NS: u64 = model(100_000_000); // live activation pause
pub const FW_MTFA: u16 = 2; // maximum time for firmware activation, 100 ms units
const _: () = assert!(FW_ACTIVATE_NS <= FW_MTFA as u64 * 100_000_000, "activation must fit MTFA");
const _: () = assert!(FW_SLOTS >= 2 && FW_SLOTS <= 7);

// ---- Activity LED ------------------------------------------------------------
pub const LED_ON_NS: u64 = 30_000_000; // blink on time
pub const LED_OFF_NS: u64 = 30_000_000; // minimum off time between blinks

// ---- NVMe admin interface ----------------------------------------------------
pub const ADMIN_QUEUE_DEPTH: usize = if cfg!(feature = "size-tiny") { 4 } else { 8 }; // admin SQ/CQ entries
pub const MAX_IO_QUEUES: usize = if cfg!(feature = "size-tiny") { 4 } else { 16 }; // I/O queue pairs the controller supports (QIDs 1..=16), each with its own priority class
pub const ADMIN_BUF_SIZE: usize = 4096; // largest admin data transfer (one page, staged in a PRP pool page)
/// Largest admin data staged in adjacent PRP pool pages (Security Send / Receive, and every admin transfer built or parsed in
/// place): two pages.  At least one pool page is left for the PRP list such a transfer may need.
pub const ADMIN_XFER_MAX: usize = 2 * PAGE_SIZE;
const _: () = assert!(ADMIN_XFER_MAX.div_ceil(PAGE_SIZE) < PRP_POOL_PAGES);
/// One scratch page per worker (Compare / Verify read the media into it), right after the NVM staging pool.
/// (This place used to hold the admin staging buffer, which admin commands no longer use.)
pub const SCRATCH_OFF: usize = NVM_STAGE_POOL_PAGES * PAGE_SIZE;
pub const SCRATCH_SIZE: usize = SSD_NUM_CTX * PAGE_SIZE;
/// PRP list page pool: controller DRAM pages that PRP list pages are fetched into.
pub const PRP_POOL_PAGES: usize = 8;
/// Simple Copy staging: every source block is read here before anything is written (ranges may overlap the destination),
/// so it holds the largest copy.  It is used inside one synchronous step (no await), so workers never share it at once.
pub const COPY_OFF: usize = SCRATCH_OFF + SCRATCH_SIZE;
pub const COPY_SIZE: usize = crate::nvmcmd::COPY_MAX_BLOCKS as usize * PAGE_SIZE;
pub const PRP_POOL_OFF: usize = COPY_OFF + COPY_SIZE;
pub const PRP_LIST_SETUP_NS: u64 = model(150); // firmware cost per list page fetched
pub const PRP_ENTRY_NS: u64 = model(5); // firmware cost per PRP entry decoded
pub const DEV_DRAM_SIZE: usize = PRP_POOL_OFF + PRP_POOL_PAGES * PAGE_SIZE;
pub const SPARE_THRESHOLD_PCT: u8 = 10; // "available spare" warning threshold
pub const TEMP_BASE_K: u16 = 308; // idle composite temperature (35 C)
pub const TEMP_WARN_K: u16 = 343; // default over-temperature threshold (70 C)
pub const TEMP_CRIT_K: u16 = 358; // critical composite temperature (85 C)

const _: () = assert!(QUEUE_DEPTH.is_power_of_two(), "QUEUE_DEPTH must be a power of two");
const _: () = assert!(MAX_XFER_BLOCKS <= 64 && MAX_XFER_BLOCKS.is_power_of_two(), "MAX_XFER_BLOCKS must be a power of two, at most 64");

/// Time to move `bytes` at `mbps` (MB/s), rounded up, in ns.
pub fn xfer_ns(bytes: usize, mbps: u32) -> u64 {
    model((bytes as u64 * 1000).div_ceil(mbps as u64))
}

// ---- computational storage (Computational Programs + Subsystem Local Memory) ---------------
/// Subsystem Local Memory namespace size (bytes).
pub const SLM_SIZE: usize = 256 * 1024;
/// Program indexes 0 .. CP_MAX_PROGRAMS-1; the first `CP_DEVICE_PROGRAMS` are
/// device-defined (built in), the rest are downloadable.
pub const CP_MAX_PROGRAMS: usize = 8;
pub const CP_DEVICE_PROGRAMS: usize = 4;
/// MAXACT: programs that can be activated at once.
pub const CP_MAX_ACTIVE: usize = 4;
/// MAXMEMRS / MAXMEMR: memory range sets, and ranges per set.
pub const CP_MAX_RANGE_SETS: usize = 8;
pub const CP_MAX_RANGES: usize = 16;
/// Largest downloadable program image (Program Too Big beyond this).
pub const CP_MAX_PROGRAM_BYTES: usize = 16 * 1024;
/// LPG: program loads happen in pieces that are a multiple of 2^LPG bytes.
pub const CP_LOAD_GRANULARITY_LOG2: u8 = 2;
/// A program that runs more than this many VM steps is aborted.
pub const CP_MAX_STEPS: u64 = 2_000_000;
/// Compute engine timing: launch overhead and time per executed step (50 MIPS core).
pub const CP_SETUP_NS: u64 = model(2_000);
pub const CP_STEP_NS: u64 = model(20);
/// Subsystem local memory timing: access overhead and bandwidth (8 GB/s).
pub const SLM_SETUP_NS: u64 = model(1_000);
pub const SLM_BYTES_PER_US: u64 = 8_000;
/// Largest SLM Read/Write/Copy, Execute Program data buffer (one staging buffer).
pub const SLM_MAX_XFER: usize = MAX_XFER_BLOCKS * PAGE_SIZE;
/// Memory Copy: maximum source ranges per command.
pub const SLM_MAX_COPY_RANGES: usize = 16;

// ---- Key Value command set (CSI 01h) -----------------------------------------------------------
/// Largest capacity Namespace Management may create the KV namespace with (bytes of keys + values).
pub const KV_CAPACITY_MAX: u64 = if cfg!(feature = "size-tiny") { 64 * 1024 } else if cfg!(feature = "size-psram") { 1024 * 1024 } else { 64 * 1024 * 1024 };
/// Bytes of keys + values the factory KV namespace can hold (its NSZE); a namespace created later takes the NSZE of its create data.
pub const KV_CAPACITY: u64 = if cfg!(feature = "size-tiny") { 16 * 1024 } else if cfg!(feature = "size-psram") { 256 * 1024 } else { 1024 * 1024 };
/// Ceilings of the command set: the longest key a command can carry (the spec's 16 bytes) and the longest value one transfer can move
/// (the worker's staging run).  The backend declares its own limits within these (`cmdset/kv/backend.rs`, `kv::KV_LIMITS`).
pub const KV_MAX_KEY_LEN: usize = 16;
pub const KV_MAX_VALUE: usize = MAX_XFER_BLOCKS * PAGE_SIZE;
/// Firmware cost of one KV command (index lookup), host transfer rate (bytes/us).
pub const KV_SETUP_NS: u64 = model(5_000);
pub const KV_BYTES_PER_US: u64 = 2_000;
/// Cost of one key returned by List.
pub const KV_LIST_PER_KEY_NS: u64 = model(200);

// ---- Zoned Namespace command set (CSI 02h) ------------------------------------------------------
/// Zones, zone size and zone capacity in logical blocks (capacity < size, as on real devices).
pub const ZNS_ZONES: usize = if cfg!(feature = "size-tiny") { 1 } else if cfg!(feature = "size-psram") { 2 } else { 16 };
pub const ZNS_ZONE_SIZE: u64 = 64;
/// Zone-to-die mapping (feature `zns-die-map`): the blocks of zone `z` are written to die `z % NUM_DIES`, so zones on different dies work in
/// parallel and one zone's writes queue on its die.  Without it zone blocks go through the page-mapped FTL's striping.
pub const ZNS_DIE_MAP: bool = cfg!(feature = "zns-die-map");
/// The die of zone `z` (meaningful with `ZNS_DIE_MAP`).
pub const fn zns_zone_die(z: usize) -> usize {
    z % NUM_DIES
}
pub const ZNS_ZONE_CAP: u64 = 56;
/// Hidden FTL pages of the zoned namespace: every zone's capacity, then two pages for the zone table (ping-pong).
pub const ZNS_PAGES: usize = if cfg!(feature = "zns") { ZNS_ZONES * ZNS_ZONE_CAP as usize + 2 } else { 0 };
/// Active / open zone resource limits (reported 0's based in Identify).
pub const ZNS_MAX_ACTIVE: usize = 6;
pub const ZNS_MAX_OPEN: usize = 4;
/// Zone Append Size Limit: 2^ZASL units of the minimum page size (4 KiB) = 8 blocks.
pub const ZNS_ZASL_LOG2: u8 = 3;
/// Zone Random Write Area (ZNS 1.1 TP 4053, from memory): window size, flush granularity (blocks) and the number of zones that can hold a ZRWA at once.
pub const ZNS_ZRWAS: u64 = 16;
pub const ZNS_ZRWAFG: u64 = 4;
pub const ZNS_MAX_ZRWA: usize = 2;
const _: () = assert!(ZNS_ZRWAS % ZNS_ZRWAFG == 0 && ZNS_ZRWAS + ZNS_ZRWAFG <= 64 && ZNS_ZRWAS + ZNS_ZRWAFG < ZNS_ZONE_CAP);
/// Firmware cost of one zoned command.
pub const ZNS_SETUP_NS: u64 = model(3_000);

// ---- ADC temperature sensing (adc.rs) ----
pub const ADC_SAMPLE_NS: u64 = 100_000_000; // one temperature update per period
pub const ADC_OVERSAMPLE: usize = 8; // conversions per update (min and max dropped, rest averaged)
pub const ADC_CONV_NS: u64 = model(4_000); // conversion time of the simulated ADC
pub const ADC_SMOOTH: usize = 4; // moving average over this many updates
pub const ADC_FAULT_LIMIT: u32 = 3; // consecutive bad updates before the sensor is declared faulty
pub const ADC_RAIL_MARGIN: u32 = 16; // codes from either rail that count as short / open
pub const ADC_STALE_NS: u64 = 1_000_000_000; // an update older than this is not used
pub const ADC_TEMP_MIN_K: f64 = 200.0; // outside this range a reading is implausible
pub const ADC_TEMP_MAX_K: f64 = 450.0;
pub const TEMP_HYST_K: u16 = 2; // a temperature warning clears this far inside its threshold

// ---- NOR flash persistence (nor.rs) ----
pub const LOG_LINES: usize = 64; // text log ring (feature `log-text`): lines kept
pub const LOG_LINE_MAX: usize = 96; // bytes per line
pub const NOR_LOG_SECTORS: usize = 4; // sectors of the record log (one is always kept erased)
pub const NOR_ERRLOG_ENTRIES: usize = 32; // error log entries kept in NOR
pub const NOR_SOON_NS: u64 = 100_000_000; // flush delay for error log entries
pub const NOR_LAZY_NS: u64 = 60_000_000_000; // flush delay for SMART counters
pub const NOR_ERASE_NS: u64 = model(45_000_000); // sector erase time of the simulated flash
pub const NOR_PROG_BYTE_NS: u64 = model(1_600); // program time per byte of the simulated flash (~0.4 ms per 256 B page)

// ---- shell / supervisor ----
pub const SHELL_LINE_MAX: usize = 128; // longest command line
pub const SHELL_WORDS_MAX: usize = 8; // words per command line
pub const SHELL_OUT_MAX: usize = 3072; // bytes of output per command
pub const WD_PERIOD_NS: u64 = 100_000_000; // watchdog feeder period
pub const WD_CMD_LIMIT_NS: u64 = 10_000_000_000; // a command in progress longer than this is stuck
pub const SHELL_CMDS_MAX: usize = 16; // registered commands
pub const SUP_STOP_TIMEOUT_NS: u64 = 500_000_000; // a service that has not acknowledged a stop by then is dropped

// ---- controller registers (see regs.rs) ----
pub const CTRL_READY_NS: u64 = model(20_000_000); // CC.EN = 1 until CSTS.RDY = 1
pub const CTRL_RESET_NS: u64 = model(5_000_000); // controller reset, after the commands have finished

// ---- write atomicity (see docs/ATOMICITY.md) ----
/// Largest write that is atomic with respect to other commands (Identify AWUN / NAWUN, 1's based here).
pub const AWUN_BLOCKS: usize = MAX_XFER_BLOCKS;
/// Largest write that survives a power loss all-or-nothing (AWUPF / NAWUPF).
pub const AWUPF_BLOCKS: usize = 1;
/// With Write Atomicity Normal disabled (DN = 1) a write is stored block by block with this gap in between.
pub const NONATOMIC_GAP_NS: u64 = model(20_000);

// ---- Device Self-test (see selftest.rs) ----
pub const SELFTEST_SEG_NS: u64 = model(5_000_000); // each of the fixed segments
pub const SELFTEST_PER_LBA_NS: u64 = model(10_000); // throttle of the media scan: time per block
pub const SELFTEST_SAMPLE: usize = 16; // blocks per namespace the short test reads

/// MCTP: time to move one packet over the (PCIe VDM) binding, and to run an NVMe-MI command.
pub const MCTP_PKT_NS: u64 = model(2_000);
/// One byte on a 100 kHz SMBus (9 clocks).
pub const SMBUS_NS_PER_BYTE: u64 = model(90_000);
pub const MCTP_MI_NS: u64 = model(20_000);

/// UART (16550 style): reference clock; the baud rate is `UART_CLK_HZ / (16 * divisor)`.
pub const UART_CLK_HZ: u64 = 1_843_200;
pub const UART_FIFO_DEPTH: usize = 16;

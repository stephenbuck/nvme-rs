# Bad-block management (`src/hw/bbt.rs`)

`BbtNand<N: NandDriver>` wraps a NAND driver and keeps a bad-block table (BBT): which blocks the factory marked bad, which went bad in service, and which two blocks hold the table itself.

**Tested only against the simulator** (`Nand`, which marks a few random blocks bad at creation and models the marker byte).  Marker values (`0x00` factory bad, `0xF0` grown bad), the marker location and the table format are from memory of common practice, not from a datasheet or a real chip.

## Table

One byte per block: `GOOD`, `FACTORY`, `GROWN`, `RESERVED`.  Two reserved blocks (the last two good blocks of die 0) hold the table as ping-pong pages: header with magic `BBT1`, version, CRC-32, then the byte map; OOB lba `BBT_LBA`.  A new page goes after the newest one; when a block fills, the other is erased and used.  A cut during an update leaves the previous page valid (`a_cut_during_a_table_update_leaves_a_valid_table`).

## Attach

`BbtNand::attach(inner, t)` looks for the newest valid table.  Found: no scan.  Not found (a new drive): read the marker of every block (timed: `2 * BLOCKS_PER_DIE * T_READ_NS`), build the table, write it.  A die with fewer than `MIN_GOOD_PERCENT` (75) good blocks is refused (`BbtError::TooManyBad`).

## In service

* Erase of a block that is not `GOOD` is refused with `NandStatus::BadBlock` and counted (`erases_refused`); the flash is not touched.
* The FTL retires a block through `NandDriver::mark_block_bad`; `BbtNand` records it as `GROWN`, writes the marker and a new table page.
* `stats().bad_blocks` counts every block that is not good, so spare-area reporting stays right.

## Limits

* `BbtNand` is not wired into `Ssd` by default; the default build still uses `Nand` directly.  Wrap a driver with it where the drive is built.
* Only one table copy pair, on die 0; a lost pair means a rescan of markers (which a grown-bad block's marker still supports, but a block that failed without a marker write is forgotten).
* Block 0 of a die is not given special treatment (some chips guarantee it good).
* No bad-block replacement by remapping: the FTL simply has fewer blocks.
* Real chips: marker position and polarity differ per vendor; the scan reads one byte, a real one reads the spare area of the first and last page.

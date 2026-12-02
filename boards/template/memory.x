/* Linker memory map for cortex-m-rt (`link.x` INCLUDEs this file; boards/template/build.rs puts this directory on the search path).
 *
 * Part: STM32H743ZI (Cortex-M7, 2 MiB flash, 1 MiB RAM in several banks).  UNTESTED: written without the part, the toolchain or a
 * probe.  Check addresses and sizes against the reference manual (RM0433, "Memory map") and edit for another part.  cortex-m-rt needs
 * only FLASH and RAM; the other regions are for this firmware's own placement and are optional.
 *
 * What the firmware needs in RAM comes from `src/config.rs` and the Cargo features, not from this file (docs/MEMORY.md, "Linker script"):
 *   controller DRAM (DEV_DRAM_SIZE)      816 KiB   write cache 512 KiB, scratch 32 KiB, copy area 256 KiB, PRP pool 16 KiB (8 contexts x 16 blocks)
 *   CMB (feature `cmb`)                  256 KiB
 *   SLM (feature `cs`)                   256 KiB
 *   PI metadata (feature `pi`)           384 KiB   (MD_BLOCKS x 64 B)
 *   FTL tables (L2P, bit set, blocks)    about 33 KiB
 *   KV store (feature `kv`)              about 1.1 MiB (KV_CAPACITY 1 MiB + index)
 *   ZNS data (feature `zns`)             4 MiB
 * so the default configuration does NOT fit this part's 1 MiB of RAM: shrink `config.rs` (SSD_NUM_CTX, MAX_XFER_BLOCKS, KV_CAPACITY,
 * SLM_SIZE, CMB_SIZE), turn features off, or put the big, rarely touched buffers (controller DRAM, KV arena) in external SDRAM (the
 * commented SDRAM region).  The NAND itself is not RAM on a board: the model in `hw/nand.rs` is replaced by a driver.
 */
MEMORY
{
  /* ---- code and constants ---- */
  /* The whole 2 MiB.  To keep bank 2 for persistence (docs/NOR.md) or firmware slots, shorten this to 1024K and add
       NVM : ORIGIN = 0x08100000, LENGTH = 1024K
     (the symbols at the end of this file then describe it). */
  FLASH   : ORIGIN = 0x08000000, LENGTH = 2048K

  /* ---- RAM ---- */
  /* cortex-m-rt puts .data / .bss / .uninit here; the heap takes the rest (see __heap_end below).  AXI SRAM: the big bank. */
  RAM     : ORIGIN = 0x24000000, LENGTH = 512K
  /* D2 domain SRAM1..3 (128K + 128K + 32K, contiguous), reachable by the DMA controllers and the CPU. */
  SRAM_D2 : ORIGIN = 0x30000000, LENGTH = 288K
  /* D3 domain SRAM4: stays powered in low-power states, reachable by BDMA. */
  SRAM_D3 : ORIGIN = 0x38000000, LENGTH = 64K
  /* DTCM: zero wait states, CPU only (no DMA): the main stack. */
  DTCM    : ORIGIN = 0x20000000, LENGTH = 128K

  /* ITCM (64K, zero-wait-state code) and external SDRAM through the FMC (board dependent): uncomment and size to the fitted part.
  ITCM    : ORIGIN = 0x00000000, LENGTH = 64K
  SDRAM   : ORIGIN = 0xC0000000, LENGTH = 32M
  */
}

/* The main stack sits at the top of DTCM: fast, and apart from the heap.  The Embassy executor runs on it; the async futures
   themselves are static (StaticCell), so stack depth is the poll frames only.  Size it from a measurement, not from this value. */
_stack_start = ORIGIN(DTCM) + LENGTH(DTCM);

/* Heap for the `alloc` the library uses at construction (docs/HEAP.md): from `__sheap` (end of .bss / .uninit, defined by
   cortex-m-rt) up to `__heap_end`.  Initialise the allocator once, before `Ssd::new()`; see boards/template/src/main.rs. */
__heap_end = ORIGIN(RAM) + LENGTH(RAM);

/* Sections for the extra regions, to be used with #[link_section = ".sram_d2"] on buffers the DMA engine reaches.  cortex-m-rt
   accepts this as an extension (`INSERT AFTER .bss`); left commented because nothing is placed there yet.

SECTIONS
{
  .sram_d2 (NOLOAD) : ALIGN(4)
  {
    *(.sram_d2 .sram_d2.*);
    . = ALIGN(4);
  } > SRAM_D2

  .sram_d3 (NOLOAD) : ALIGN(4)
  {
    *(.sram_d3 .sram_d3.*);
    . = ALIGN(4);
  } > SRAM_D3
} INSERT AFTER .bss;
*/

/* With an NVM region defined above:
     extern "C" { static __nvm_start: u8; static __nvm_end: u8; }
__nvm_start = ORIGIN(NVM);
__nvm_end   = ORIGIN(NVM) + LENGTH(NVM);
*/

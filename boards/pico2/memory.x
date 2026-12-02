/* Raspberry Pi Pico 2 (RP2350A, 4 MiB flash).  UNTESTED: written from memory of the embassy-rp RP235x examples, without the part or a toolchain.
 * Check the section lines against the embassy-rp `examples/rp235x/memory.x` of the version you use: the IMAGE_DEF block (.start_block) is what lets
 * the boot ROM accept the image, and getting it wrong gives a board that does not start.
 *
 * Flash map (the XIP window is at 0x10000000; the flash driver takes offsets from the start of the chip):
 *   0x000000 .. 0x100000  code (1 MiB; the image is a few hundred KiB, check `size`)
 *   0x100000 ..           the drive's flash media, NOR_NAND_BYTES = 1,179,648 B with the `size-tiny` geometry (MEDIA_OFFSET in src/main.rs)
 * RAM: 512 KiB striped SRAM0..7 as one region; SRAM8 / SRAM9 (4 KiB each) are left to the HAL.  The heap is everything after .bss.
 */
MEMORY
{
    FLASH : ORIGIN = 0x10000000, LENGTH = 1024K
    RAM   : ORIGIN = 0x20000000, LENGTH = 512K
    SRAM8 : ORIGIN = 0x20080000, LENGTH = 4K
    SRAM9 : ORIGIN = 0x20081000, LENGTH = 4K
}

/* The main stack at the top of RAM would collide with the heap end: keep 16 KiB for it below __heap_end. */
__heap_end = ORIGIN(RAM) + LENGTH(RAM) - 16K;

SECTIONS {
    .start_block : ALIGN(4)
    {
        __start_block_addr = .;
        KEEP(*(.start_block));
        KEEP(*(.boot_info));
    } > FLASH
} INSERT AFTER .vector_table;

_stext = ADDR(.start_block) + SIZEOF(.start_block);

SECTIONS {
    .bi_entries : ALIGN(4)
    {
        __bi_entries_start = .;
        KEEP(*(.bi_entries));
        . = ALIGN(4);
        __bi_entries_end = .;
    } > FLASH
} INSERT AFTER .text;

SECTIONS {
    .end_block : ALIGN(4)
    {
        __end_block_addr = .;
        KEEP(*(.end_block));
    } > FLASH
} INSERT AFTER .uninit;

PROVIDE(start_to_end = __end_block_addr - __start_block_addr);
PROVIDE(end_to_start = __start_block_addr - __end_block_addr);

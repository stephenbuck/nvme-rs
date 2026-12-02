/* Raspberry Pi Pico (RP2040, 2 MiB flash, 264 KiB SRAM).  UNTESTED: written from memory of the embassy-rp RP2040 examples (`memory.x`), without the
 * part or a toolchain.  Check it against the embassy-rp example of the version you use.
 *
 * Flash map (the XIP window is at 0x10000000; the flash driver takes offsets from the start of the chip):
 *   0x000000 .. 0x000100  boot2 (second stage bootloader, 256 B, from embassy-rp's `boot2-w25q080` feature or the rp2040-boot2 crate)
 *   0x000100 .. 0x0C0000  code (768 KiB less boot2; the image is a few hundred KiB, check `size`)
 *   0x0C0000 ..           the drive's flash media, NOR_NAND_BYTES = 1,179,648 B with the `size-tiny` geometry (MEDIA_OFFSET in src/main.rs), ends at 0x1E0000
 * RAM: the four 64 KiB striped banks as one region; the two 4 KiB banks (SRAM4/5) are left to the HAL.  The heap is everything after .bss.
 */
MEMORY
{
    BOOT2 : ORIGIN = 0x10000000, LENGTH = 0x100
    FLASH : ORIGIN = 0x10000100, LENGTH = 768K - 0x100
    RAM   : ORIGIN = 0x20000000, LENGTH = 256K
    SRAM4 : ORIGIN = 0x20040000, LENGTH = 4K
    SRAM5 : ORIGIN = 0x20041000, LENGTH = 4K
}

EXTERN(BOOT2_FIRMWARE)

SECTIONS {
    /* the boot2 blob goes first, in the flash */
    .boot2 ORIGIN(BOOT2) :
    {
        KEEP(*(.boot2));
    } > BOOT2
} INSERT BEFORE .text;

/* The main stack at the top of RAM would collide with the heap end: keep 8 KiB for it below __heap_end. */
__heap_end = ORIGIN(RAM) + LENGTH(RAM) - 8K;

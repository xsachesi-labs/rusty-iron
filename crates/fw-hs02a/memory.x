/* Nations N32L403 (128 KB flash, 24 KB SRAM) with 22 KB factory USB bootloader.
 *
 * 0x08000000 .. 0x08005800  (22 KB)   Factory USB mass-storage bootloader (immutable)
 * 0x08005800 .. 0x0801E800  (100 KB)  User firmware FLASH (VTOR = 0x08005800)
 * 0x0801E800 .. 0x0801F000  (2 KB)    Ping-pong settings page A
 * 0x0801F000 .. 0x0801F800  (2 KB)    Ping-pong settings page B
 * 0x0801F800 .. 0x08020000  (2 KB)    Stock factory calibration page (read-only)
 */
MEMORY
{
  FLASH : ORIGIN = 0x08005800, LENGTH = 100K
  RAM   : ORIGIN = 0x20000000, LENGTH = 24K
}

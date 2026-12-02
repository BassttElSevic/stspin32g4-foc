/* The CubeMX linker script places the .data load image after all Flash code
 * and constants. Reserve the last 2 KiB for board parameters. */
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(FLASH) + LENGTH(FLASH) - 2048,
       "V2 application overlaps the reserved parameter page")

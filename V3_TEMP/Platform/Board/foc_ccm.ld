/* G431: 0x10002200..0x100027ff and 0x20007a00..0x20007fff
 * address the same 1536 bytes. Keep the main stack strictly below this code. */
_estack = 0x20007a00;
SECTIONS
{
  .foc_ccm 0x10002200 :
  {
    __foc_ccm_start = .;
    *(.foc_ccm_text)
    . = ALIGN(4);
    __foc_ccm_end = .;
  } AT> FLASH
}
__foc_ccm_load = LOADADDR(.foc_ccm);
ASSERT(SIZEOF(.foc_ccm) > 0 && SIZEOF(.foc_ccm) <= 1536, "FOC CCM reserve exceeded")
ASSERT(ADDR(._user_heap_stack) + SIZEOF(._user_heap_stack) <= _estack, "FOC CCM overlaps stack reserve")
ASSERT(LOADADDR(.foc_ccm) + SIZEOF(.foc_ccm) <= ORIGIN(FLASH) + LENGTH(FLASH) - 2048,
       "FOC CCM load image overlaps parameter page")

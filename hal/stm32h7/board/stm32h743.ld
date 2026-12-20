/* STM32H743/H753 memory layout for the flight firmware (NUCLEO-H753ZI and the rev A board).

   Code and constants run from flash through the I-cache. Data, bss and the stack live in
   DTCM (zero wait states, not cached, no cache maintenance). DMA1/2 cannot reach DTCM, so DMA
   buffers go in .axi_bss (AXI SRAM) with explicit cache maintenance or an MPU region.

   No heap section and no _sbrk on purpose: any malloc/new in the flight path fails the link. */
ENTRY(Reset_Handler)

MEMORY
{
  FLASH   (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K  /* the H743VGT6 on rev A; the Nucleo has 2048K */
  ITCM    (xrw) : ORIGIN = 0x00000000, LENGTH = 64K
  DTCM    (rw)  : ORIGIN = 0x20000000, LENGTH = 128K
  AXISRAM (rw)  : ORIGIN = 0x24000000, LENGTH = 512K
}

_stack_size = 16K;
_estack = ORIGIN(DTCM) + LENGTH(DTCM);

SECTIONS
{
  .isr_vector : {
    . = ALIGN(1024);   /* VTOR needs the table aligned to its size rounded up (166 words) */
    KEEP(*(.isr_vector))
  } > FLASH

  .text : {
    *(.text*)
    *(.rodata*)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
  } > FLASH

  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH
  .ARM.exidx : {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > FLASH

  .preinit_array : {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } > FLASH
  .init_array : {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } > FLASH
  .fini_array : {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } > FLASH

  _sidata = LOADADDR(.data);
  .data : {
    . = ALIGN(4);
    _sdata = .;
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } > DTCM AT > FLASH

  .bss (NOLOAD) : {
    . = ALIGN(4);
    _sbss = .;
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
  } > DTCM

  /* Fails the link if data + bss leave less than _stack_size for the stack. */
  .stack_reserve (NOLOAD) : {
    . = ALIGN(8);
    . = . + _stack_size;
  } > DTCM

  /* Zeroed at boot. For DMA buffers and anything too big for DTCM. */
  .axi_bss (NOLOAD) : {
    . = ALIGN(32);
    _saxi_bss = .;
    *(.axi_bss*)
    . = ALIGN(32);
    _eaxi_bss = .;
  } > AXISRAM
}

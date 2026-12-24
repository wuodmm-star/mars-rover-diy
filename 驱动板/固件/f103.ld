ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 64K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 20K
}
_top = 0x20005000;
SECTIONS
{
  .text : { KEEP(*(.v)) *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  _sl = LOADADDR(.data);
  .data : { _sd = .; *(.data*) . = ALIGN(4); _ed = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { _sb = .; *(.bss*) *(COMMON) . = ALIGN(4); _eb = .; } > RAM
}

/* Link layout of the STM32L4 clock emulator test firmware */
MEMORY
{
	FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 0x20000
	RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 0x4000
}

ENTRY(SystemInit)

SECTIONS
{
	.text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
	.ARM.exidx : { *(.ARM.exidx*) } > FLASH
	.data : { *(.data*) . = ALIGN(4); } > RAM AT > FLASH
	.bss : { *(.bss*) *(COMMON) . = ALIGN(4); } > RAM
}

ENTRY(_rom_start)
SECTIONS {
	. = 0x08000000;
	.text : { KEEP(*(.header)) *(.text*) *(.rodata*) }
	/DISCARD/ : { *(.data*) *(.bss*) *(.ARM.*) *(.comment) }
}

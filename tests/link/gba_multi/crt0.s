@ Entry and cartridge header. With no BIOS, mGBA's own starts here; the
@ header is left zero apart from the fixed byte and its checksum.
	.section .header, "ax"
	.arm
	.global _rom_start
_rom_start:
	b _start
	.fill 0xB2 - 4, 1, 0
	.byte 0x96
	.fill 0xBD - 0xB3, 1, 0
	.byte 0x51
	.fill 0xC0 - 0xBE, 1, 0
_start:
	mov r0, #0x12
	msr cpsr_c, r0
	ldr sp, =0x03007FA0
	mov r0, #0x1F
	msr cpsr_c, r0
	ldr sp, =0x03007F00
	bl main
1:	b 1b

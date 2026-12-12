// Single PICOBIN block: executable, RP2350, RISC-V, explicit PC and SP.
.section .Version,"a"
.balign 4
.global RpImageDef
RpImageDef:
.word 0xffffded3
.word 0x11010142
.word 0x00000344
.word ResetEntry
.word __StackTop
.word 0x000004ff
.word 0
.word 0xab123579

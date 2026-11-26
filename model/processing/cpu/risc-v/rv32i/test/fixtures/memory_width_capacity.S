.section .text
.globl _start
.option norvc
.option norelax
.macro check reg, value, code
 li t5,\value
 li a0,\code
 bne \reg,t5,failed
.endm
_start:

 // All 16384 words receive unique address-dependent data. Readback detects aliases.
 li t0,0x10000
 li t1,0x20000
 li t2,0x5a5aa5a5
fill:
 xor t3,t0,t2
 sw t3,0(t0)
 addi t0,t0,4
 bltu t0,t1,fill
 li t0,0x10000
verify:
 xor t3,t0,t2
 lw t4,0(t0)
 li a0,101
 bne t3,t4,failed
 addi t0,t0,4
 bltu t0,t1,verify
 // Distinguish byte lane, extension, masking and little-endian word order.
 li t0,0x10000
 li t1,0x80ff7f01
 sw t1,0(t0)
 lb t2,0(t0)
 check t2,1,102
 lb t2,1(t0)
 check t2,127,103
 lb t2,2(t0)
 check t2,-1,104
 lb t2,3(t0)
 check t2,-128,105
 lbu t2,2(t0)
 check t2,255,106
 lbu t2,3(t0)
 check t2,128,107
 lh t2,0(t0)
 check t2,0x7f01,108
 lh t2,2(t0)
 check t2,0xffff80ff,109
 lhu t2,2(t0)
 check t2,0x80ff,110
 li t1,0x12
 sb t1,0(t0)
 li t1,0x34
 sb t1,1(t0)
 li t1,0x56
 sb t1,2(t0)
 li t1,0x78
 sb t1,3(t0)
 lw t2,0(t0)
 check t2,0x78563412,111
 li t1,0xabcd
 sh t1,0(t0)
 lw t2,0(t0)
 check t2,0x7856abcd,112
 li t1,0x8765
 sh t1,2(t0)
 lw t2,0(t0)
 check t2,0x8765abcd,113
 // Last word and last byte are valid and do not alias the first word.
 li t0,0x1fffc
 li t1,0x12345678
 sw t1,0(t0)
 lw t2,0(t0)
 check t2,0x12345678,114
 li t1,0xee
 sb t1,3(t0)
 lw t2,0(t0)
 check t2,0xee345678,115
 li t0,0x10000
 lw t2,0(t0)
 check t2,0x8765abcd,116
 // GPIO low nibble readback and higher-byte masking are observable MMIO behavior.
 li t0,0x10000000
 li t1,0xa5
 sw t1,0(t0)
 lw t2,0(t0)
 check t2,5,117
 li t1,0xff
 sb t1,1(t0)
 lw t2,0(t0)
 check t2,5,118
 lbu t2,1(t0)
 check t2,0,119
 // Read the last physical ROM word via the separate data-side ROM alias.
 li t0,0x2000fffc
 lw t2,0(t0)
 check t2,0x89abcdef,120
 j passed

passed:
 li a0,0
failed:
 li t6,0x10000010
 sw a0,0(t6)
 ebreak
 j failed

.org 0xfffc
.word 0x89abcdef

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
.word 0x02000033
li a0,201
li t6,0x10000010
sw a0,0(t6)
ebreak

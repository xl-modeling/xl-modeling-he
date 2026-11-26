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
li t0,0x10000010
sw zero,0(t0)
li t0,0xfffc
jalr zero,0(t0)
.org 0xfffc
ebreak

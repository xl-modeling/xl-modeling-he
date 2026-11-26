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

 li t0,0x7fffffff
 addi t1,t0,1
 check t1,0x80000000,1
 li t2,1
 add t3,t0,t2
 check t3,0x80000000,2
 sub t3,t2,t0
 check t3,0x80000002,3
 li t0,0x55aa00ff
 li t1,0x0ff00ff0
 and t2,t0,t1
 check t2,0x05a000f0,4
 or t2,t0,t1
 check t2,0x5ffa0fff,5
 xor t2,t0,t1
 check t2,0x5a5a0f0f,6
 andi t2,t0,0x7ff
 check t2,0xff,7
 ori t2,t0,0x700
 check t2,0x55aa07ff,8
 xori t2,t0,-1
 check t2,0xaa55ff00,9
 li t0,0x80000001
 slli t2,t0,31
 check t2,0x80000000,10
 srli t2,t0,31
 check t2,1,11
 srai t2,t0,31
 check t2,-1,12
 li t1,32
 sll t2,t0,t1
 check t2,0x80000001,13
 li t1,31
 srl t2,t0,t1
 check t2,1,14
 sra t2,t0,t1
 check t2,-1,15
 li t0,-1
 li t1,1
 slt t2,t0,t1
 check t2,1,16
 sltu t2,t0,t1
 check t2,0,17
 slti t2,t0,0
 check t2,1,18
 sltiu t2,t0,1
 check t2,0,19
 lui t2,0xabcde
 check t2,0xabcde000,20
auipc_site:
 auipc t0,0
 la t1,auipc_site
 li a0,21
 bne t0,t1,failed
 li t0,3
 li t1,3
 li a0,22
 beq t0,t1,1f
 j failed
1: li a0,23
 bne t0,t1,failed
 li t0,-1
 li t1,1
 li a0,24
 blt t0,t1,2f
 j failed
2: li a0,25
 bge t0,t1,failed
 bge t1,t0,3f
 j failed
3: li a0,26
 bltu t0,t1,failed
 bltu t1,t0,4f
 j failed
4: li a0,27
 bgeu t1,t0,failed
 bgeu t0,t1,5f
 j failed
5: li t2,3
backward_loop:
 addi t2,t2,-1
 bne t2,zero,backward_loop
 check t2,0,28
 jal ra,subroutine
return_site:
 check t2,0x1357,29
 la t0,return_site
 li a0,30
 bne ra,t0,failed
 la t0,indirect_subroutine
 ori t0,t0,1
 jalr ra,0(t0)
indirect_return:
 check t2,0x2468,31
 la t0,indirect_return
 li a0,32
 bne ra,t0,failed
 li zero,-1
 check zero,0,33
 fence
 j passed
subroutine:
 li t2,0x1357
 jalr zero,0(ra)
indirect_subroutine:
 li t2,0x2468
 jalr zero,0(ra)

passed:
 li a0,0
failed:
 li t6,0x10000010
 sw a0,0(t6)
 ebreak
 j failed

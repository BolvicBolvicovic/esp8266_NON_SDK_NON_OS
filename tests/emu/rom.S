/* Stand-ins for ESP8266 mask ROM functions, call0 ABI, output via semihosting. See AGENTS.md. */
.section .vec_debug,"ax"
 j fault
.section .vec_nmi,"ax"
 j fault
.section .vec_kernel,"ax"
 j fault
.section .vec_user,"ax"
 j fault
.section .vec_double,"ax"
 j fault
.section .vec_reset,"ax"
 j reset

.text
.literal_position
.align 4
.global reset
reset:
 movi a1, 0x3ffffff0
 movi a0, ENTRY
 jx a0

/* print NUL string in a2 */
.align 4
puts_:
 mov a4, a2
 mov a5, a2
1: l8ui a6, a5, 0
 beqz a6, 2f
 addi a5, a5, 1
 j 1b
2: sub a5, a5, a4
 movi a3, 1
 movi a2, 4
 simcall
 ret

.align 4
puthex_:            /* a2 = value */
 movi a3, hexbuf
 movi a4, 8
1: extui a5, a2, 28, 4
 slli a2, a2, 4
 movi a6, digits
 add a6, a6, a5
 l8ui a6, a6, 0
 s8i a6, a3, 0
 addi a3, a3, 1
 addi a4, a4, -1
 bnez a4, 1b
 movi a2, hexbuf
 j puts_

.align 4
fault:
 movi a2, m_fault
 call0 puts_
 rsr a2, exccause
 call0 puthex_
 movi a2, m_pc
 call0 puts_
 rsr a2, epc1
 call0 puthex_
 movi a2, m_nl
 call0 puts_
 movi a2, 1
 movi a3, 2
 simcall

.align 4
f_printf:           /* prints the format string only */
 addi a1, a1, -16
 s32i a0, a1, 0
 call0 puts_
 l32i a0, a1, 0
 addi a1, a1, 16
 ret
.align 4
f_delay:            /* log GPIO set/clear registers, stop after 8 delays */
 addi a1, a1, -16
 s32i a0, a1, 0
 movi a2, m_set
 call0 puts_
 movi a2, 0x60000304
 l32i a2, a2, 0
 call0 puthex_
 movi a2, m_clr
 call0 puts_
 movi a2, 0x60000308
 l32i a2, a2, 0
 call0 puthex_
 movi a2, m_nl
 call0 puts_
 movi a2, 0x60000304
 movi a3, 0
 s32i a3, a2, 0
 s32i a3, a2, 4
 movi a2, count
 l32i a3, a2, 0
 addi a3, a3, 1
 s32i a3, a2, 0
 blti a3, 8, 1f
 movi a2, 1
 movi a3, 0
 simcall
1: l32i a0, a1, 0
 addi a1, a1, 16
 ret
.align 4
f_memset:
 mov a5, a2
 beqz a4, 2f
1: s8i a3, a5, 0
 addi a5, a5, 1
 addi a4, a4, -1
 bnez a4, 1b
2: ret
.align 4
f_strcpy:
 mov a5, a2
1: l8ui a4, a3, 0
 s8i a4, a5, 0
 addi a3, a3, 1
 addi a5, a5, 1
 bnez a4, 1b
 ret
.align 4
f_nop:
 ret

.data
digits: .ascii "0123456789abcdef"
hexbuf: .space 9
.align 4
count: .word 0
m_fault: .asciz "\n*** CPU EXCEPTION cause=0x"
m_pc: .asciz " pc=0x"
m_nl: .asciz "\n"
m_set: .asciz "  [delay] gpio_set=0x"
m_clr: .asciz " gpio_clr=0x"

.macro rom name, target
.section .rom_\name,"ax"
 j \target
.endm
 rom ets_printf, f_printf
 rom ets_delay_us, f_delay
 rom memset, f_memset
 rom strcpy, f_strcpy
 rom uart_div_modify, f_nop
 rom ets_update_cpu_frequency, f_nop
 rom rom_i2c_writeReg, f_nop

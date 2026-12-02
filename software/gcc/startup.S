/* The IRQ table and weak aliases are generated from the Keil vector table. */
.syntax unified
.cpu cortex-m4
.thumb

.section .text.Reset_Handler,"ax",%progbits
.global Reset_Handler
.thumb_func
Reset_Handler:
    ldr r0, =_sidata
    ldr r1, =_sdata
    ldr r2, =_edata
1:  cmp r1, r2
    bhs 2f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 1b
2:  ldr r1, =_sbss
    ldr r2, =_ebss
    movs r3, #0
3:  cmp r1, r2
    bhs 4f
    str r3, [r1], #4
    b 3b
4:  bl SystemInit
    bl main

.global Default_Handler
.thumb_func
Default_Handler:
    b Default_Handler

#include "vectors.inc"

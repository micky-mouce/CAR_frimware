.syntax unified
.cpu cortex-m4
.thumb

.section .isr_vector,"a",%progbits
.global vectors
vectors:
    .word _estack
    .word Reset_Handler
    .rept 13
    .word Default_Handler
    .endr
    .word SysTick_Handler
    .rept 37
    .word Default_Handler
    .endr
    .word USART1_IRQHandler
    .word Default_Handler
    .word USART3_IRQHandler

.section .text.Reset_Handler,"ax",%progbits
.thumb_func
.global Reset_Handler
Reset_Handler:
    cpsid i
    ldr r0, =_sidata
    ldr r1, =_sdata
    ldr r2, =_edata
1:  cmp r1, r2
    bcs 2f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 1b
2:  ldr r1, =_sbss
    ldr r2, =_ebss
    movs r3, #0
3:  cmp r1, r2
    bcs 4f
    str r3, [r1], #4
    b 3b
4:  bl SystemInit
    cpsie i
    bl main
    b Default_Handler

.thumb_func
.global Default_Handler
Default_Handler:
    cpsid i
    b .

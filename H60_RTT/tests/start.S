.syntax unified
.thumb
.section .vectors,"a"
.word 0x20010000, test_start
.text
.global test_start, test_done
.thumb_func
test_start:
    bl main
.thumb_func
test_done:
    ldr r2, =0x20026
    push {r0}
    push {r2}
    mov r1, sp
    movs r0, #0x20
    bkpt 0xab
    b .

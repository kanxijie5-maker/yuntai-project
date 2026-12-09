        PRESERVE8
        THUMB
        AREA RESET, DATA, READONLY
        EXPORT __Vectors
        IMPORT |Image$$ARM_LIB_STACK$$ZI$$Limit|
__Vectors
        DCD |Image$$ARM_LIB_STACK$$ZI$$Limit|, Reset_Handler
        GBLA i
i       SETA 0
        WHILE i < 78
        DCD Default_Handler
i       SETA i + 1
        WEND
        AREA |.text|, CODE, READONLY
Reset_Handler PROC
        EXPORT Reset_Handler
        IMPORT SystemInit
        IMPORT __main
        BL SystemInit
        B __main
        ENDP
Default_Handler PROC
        CPSID i
        B Default_Handler
        ENDP
boot_jump PROC
        EXPORT boot_jump
        ; 线程态跳转，不在 C 中改 MSP 后再使用旧栈。应用的 Reset_Handler 再次设定 VTOR。
        LDR r1, =0xE000ED08
        STR r0, [r1]
        LDR r1, [r0]
        LDR r2, [r0, #4]
        DSB
        ISB
        MSR MSP, r1
        CPSIE i
        BX r2
        ENDP
        LTORG
        END

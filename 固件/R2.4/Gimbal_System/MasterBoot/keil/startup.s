        PRESERVE8
        THUMB
        AREA RESET, DATA, READONLY
        EXPORT __Vectors
        IMPORT |Image$$ARM_LIB_STACK$$ZI$$Limit|
__Vectors
        DCD |Image$$ARM_LIB_STACK$$ZI$$Limit|, Reset_Handler
        GBLA i
i       SETA 0
        WHILE i < 96
        DCD Default_Handler
i       SETA i + 1
        WEND
        AREA |.text|, CODE, READONLY
Reset_Handler PROC
        EXPORT Reset_Handler
        IMPORT __main
        ; 常规启动只读 Flash。保持复位时钟和外设状态，由 APP 自己执行 SystemInit。
        LDR r0, =0xE000ED88
        LDR r1, [r0]
        ORR r1, r1, #0x00F00000
        STR r1, [r0]
        DSB
        ISB
        B __main
        ENDP
boot_jump PROC
        EXPORT boot_jump
        CPSID i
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
Default_Handler PROC
        CPSID i
        B Default_Handler
        ENDP
        LTORG
        END

# JTAG: resets the chain and reads every device's IDCODE, whatever is on it.
# Pin 0 TCK, 1 TMS, 2 TDI, 3 TDO (in).  Up to 8 devices.
# After a reset each device with an IDCODE has it in its data register, and
# starts with a 1; one without has a single 0.  TDI is 1 throughout, so an
# IDCODE of all ones means the end of the chain.
.equ HALF 20                 # cycles of delay in each half of TCK
        setp 0x06
        setm 0x07
        li r5, ids
        li r2, 5
reset:  call clock           # five clocks with TMS high
        addi r2, -1
        jnz reset
        clr1 0x02
        call clock           # Run-Test/Idle
        set1 0x02
        call clock           # Select-DR
        clr1 0x02
        call clock           # Capture-DR
        call clock           # Shift-DR
device: call clock           # its first bit
        li r4, 15
        shl r3, 15
        mov r1, r3
        jz store             # a 0: no IDCODE, noted as 0
        call bits
        mov r6, r1           # low half
        li r4, 16
        call bits            # high half
        mov r7, r6
        and r7, r1
        addi r7, 1
        jz done              # all ones: that was us
store:  stw r1, r5, 1
        jz none
        stw r6, r5
none:   addi r5, 2
        ldw r7, r0, count
        addi r7, 1
        stw r7, r0, count
        andi r7, 8
        jz device
done:   set1 0x02
        call clock           # Exit1-DR
        call clock           # Update-DR
        clr1 0x02
        call clock           # Run-Test/Idle
        halt

bits:   call clock           # r4 more bits into r1, first one lowest
        shl r3, 15
        shr r1, 1
        or r1, r3
        addi r4, -1
        jnz bits
        ret
clock:  dlyi HALF
        in r3                # TDO changed when TCK last fell
        set1 0x01
        dlyi HALF
        clr1 0x01
        shr r3, 3
        andi r3, 1
        ret
count:  .word 0
ids:    .space 16            # low and high half of each

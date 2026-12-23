# SWD: switches an ARM debug port from JTAG to SWD and reads its DPIDR.
# Pin 0 SWCLK, 1 SWDIO (both ways).  Results: ack (1 is OK), id, and bad,
# which is 1 if the parity was wrong.
.equ HALF 12                 # cycles of delay in each half of SWCLK
        setp 0x02
        setm 0x03
        call ones
        li r1, 0x73CF        # the JTAG-to-SWD sequence, 0xE79E, lowest bit
        shl r1, 1            # first
        li r4, 16
        call send
        call ones
        li r1, 0             # two idle clocks, then the request: start, DP,
        li r4, 2             # read, address 0, parity, stop, park
        call send
        li r1, 0xA5
        li r4, 8
        call send
        setm 0x01            # turnaround: the target drives from here
        call clock
        li r4, 3
        call read
        shr r1, 13
        stw r1, r0, ack
        addi r1, -1
        jnz over             # WAIT, FAULT, or nobody there
        li r6, 0             # parity
        li r4, 16
        call read
        stw r1, r0, id
        li r4, 16
        call read
        stw r1, r0, id_hi
        li r4, 1
        call read
        andi r6, 1
        stw r6, r0, bad
over:   call clock           # turnaround: ours again
        setp 0x00
        setm 0x03
        li r1, 0
        li r4, 8
        call send
        halt

ones:   set1 0x02            # at least 50 clocks with SWDIO high: line reset
        li r4, 56
one:    call clock
        addi r4, -1
        jnz one
        ret
send:   mov r3, r1           # r4 bits of r1, lowest first
        andi r3, 1
        jz low
        set1 0x02
        jmp put
low:    clr1 0x02
put:    call clock
        shr r1, 1
        addi r4, -1
        jnz send
        ret
read:   li r1, 0             # r4 bits into the top of r1; r6 adds them up
more:   call clock
        add r6, r3
        shl r3, 15
        shr r1, 1
        or r1, r3
        addi r4, -1
        jnz more
        ret
clock:  dlyi HALF
        in r3                # what the target put there after the last rise
        set1 0x01
        dlyi HALF
        clr1 0x01
        shr r3, 1
        andi r3, 1
        ret
ack:    .word 0
id:     .word 0
id_hi:  .word 0
bad:    .word 0

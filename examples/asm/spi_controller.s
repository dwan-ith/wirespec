# SPI controller, modes 0 to 3: sends 4 bytes and stores the 4 it gets back.
# Pin 0 SCLK, 1 MOSI, 2 MISO (in), 3 CS_N.
.equ MODE 0
.equ HALF 10                 # cycles of delay in each half of the clock
        li r6, MODE
        li r7, HALF
        setp 0x08
        mov r1, r6
        andi r1, 2
        jz idle              # CPOL: the level SCLK rests at
        setp 0x09
idle:   setm 0x0B
        andi r6, 1           # CPHA
        dlyr r7
        clr1 0x08
        li r2, 0
byte:   ldw r1, r2, out
        shl r1, 8
        li r3, 8
bit:    and r6, r6
        jz lead
        dlyr r7              # CPHA 1: data changes on the first edge
        tog1 0x01
lead:   mov r4, r1           # MOSI = bit 15
        shr r4, 15
        jz zero
        set1 0x02
        jmp edge
zero:   clr1 0x02
edge:   dlyr r7
        in r4                # the pin as it was 2 cycles ago
        tog1 0x01            # the edge both sides sample on
        shl r1, 1
        shr r4, 2
        andi r4, 1
        or r1, r4
        and r6, r6
        jnz trail
        dlyr r7
        tog1 0x01            # CPHA 0: and data changes after the second
trail:  addi r3, -1
        jnz bit
        andi r1, 0xFF
        stw r1, r2, got
        addi r2, 1
        li r4, 4
        cmp r2, r4
        jnz byte
        dlyr r7
        set1 0x08
        halt
out:    .word 0x9F 0xA5 0x01 0xFE
got:    .space 4

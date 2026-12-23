# PS/2 host: sends the keyboard a command, then stores the 4 bytes that come
# back.  Pin 0 CLK, 1 DATA, both open-drain; the keyboard makes the clock.
# A byte with wrong parity is stored with bit 8 set.
.equ COMMAND 0xF4            # enable scanning; answered with 0xFA
        setp 0x03
        setod 0x03
        setm 0x03
        li r6, 1             # CLK
        li r1, COMMAND
        li r2, 1             # odd parity
        li r4, 8
par:    mov r3, r1
        shr r3, 7
        xor r2, r3
        shl r1, 1
        andi r1, 0xFF
        addi r4, -1
        jnz par
        andi r2, 1
        shl r2, 8
        li r1, COMMAND
        or r1, r2
        ori r1, 0x200        # command, parity, stop bit
        li r3, 5500          # hold CLK low for 110 us: we want to send
        clr1 0x01
        dlyr r3
        clr1 0x02            # start bit
        dlyi 50
        set1 0x01
        li r4, 10
send:   call fall            # change DATA while CLK is low
        mov r3, r1
        andi r3, 1
        jz low
        set1 0x02
        jmp next
low:    clr1 0x02
next:   shr r1, 1
        addi r4, -1
        jnz send
        call fall            # the keyboard holds DATA low: acknowledged
        in r3
        andi r3, 2
        stw r3, r0, nak

        li r5, got
byte:   li r4, 11
        li r2, 0
bit:    call fall
        in r3
        andi r3, 2
        shl r3, 14
        shr r1, 1
        or r1, r3
        shr r3, 15
        add r2, r3           # ones: odd with the parity bit, plus the stop bit
        addi r4, -1
        jnz bit
        shr r1, 6            # past the start bit
        andi r1, 0xFF
        andi r2, 1
        jz good
        ori r1, 0x100
good:   stw r1, r5
        addi r5, 1
        li r3, end
        cmp r5, r3
        jnz byte
        halt
fall:   waitp r6, r6, 0      # high,
        waitp r6, r0, 0      # then low
        ret
nak:    .word 0
got:    .space 4
end:

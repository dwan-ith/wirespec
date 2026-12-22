# I2C controller: reads 2 bytes from register 0x05 of the device at 0x48, with
# a repeated START.  Waits for clock stretching.  Pin 0 SCL, 1 SDA, open drain.
# Result in `got`; `err` is 1 if the device did not acknowledge.
.equ LOW  71                 # delays in the two halves of a clock: 71 and 41
.equ HIGH 41                 # for 400 kHz at 50 MHz, 262 and 225 for 100 kHz
        setp 0x03
        setod 0x03
        setm 0x03
        li r6, 1
        dlyi LOW
        clr1 0x02            # START
        dlyi HIGH
        clr1 0x01
        li r1, 0x4800        # address 0x48 << 1, write; the byte is in 15:8
        shl r1, 1
        call write
        jnz nack
        li r1, 0x0500        # register
        call write
        jnz nack
        set1 0x02            # repeated START
        dlyi 4
        dlyi LOW
        set1 0x01
        waitp r6, r6, 0
        dlyi LOW
        clr1 0x02
        dlyi HIGH
        clr1 0x01
        li r1, 0x4880        # the address again, read
        shl r1, 1
        call write
        jnz nack
        li r2, 0             # acknowledge the first byte
        call read
        li r5, got
        stw r1, r5
        li r2, 2             # not the last
        call read
        stw r1, r5, 1
        jmp stop
nack:   li r1, 1
        li r5, err
        stw r1, r5
stop:   clr1 0x02
        dlyi 4
        dlyi LOW
        set1 0x01
        waitp r6, r6, 0
        dlyi HIGH
        set1 0x02
        dlyi LOW
        halt

# one clock: SCL high once the device lets it, then low; r3 = pins while high
clock:  dlyi LOW
        set1 0x01
        waitp r6, r6, 0
        dlyi HIGH
        in r3
        clr1 0x01
        ret

# send bits 15:8 of r1; Z set if acknowledged
write:  li r4, 8
wbit:   add r1, r1           # C = the next bit
        jc wone
        clr1 0x02
        jmp wclk
wone:   set1 0x02
wclk:   call clock
        addi r4, -1
        jnz wbit
        set1 0x02            # let the device answer
        dlyi 3
        call clock
        andi r3, 2
        ret

# receive a byte into r1, then answer with SDA = r2 (0 or 2)
read:   set1 0x02
        li r4, 8
        li r1, 0
rbit:   call clock
        shl r1, 1
        andi r3, 2
        shr r3, 1
        or r1, r3
        addi r4, -1
        jnz rbit
        and r2, r2
        jnz rack
        clr1 0x02
rack:   call clock
        ret
got:    .space 2
err:    .word 0

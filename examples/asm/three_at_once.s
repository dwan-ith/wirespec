# Three protocols at the same time on one core with no interrupts:
#   UART in   pin 2, 115200 baud    a byte picks the sensor register to read
#   UART out  pin 3, 115200 baud    every reading, as one byte
#   I2C       pins 0 SCL, 1 SDA     controller, 400 kHz, sensor at 0x48
# RX samples the UART input four times per bit into 16-bit words, and TX sends
# characters, both without the program's help.  The program does one I2C byte,
# then calls `serve`, which waits for the next word of samples.  That wait keeps
# everything in step: one turn is 16 samples, 1736 cycles, and what the program
# does in a turn always takes less.
.equ SAMPLE 108              # cycles per sample: 50 MHz / 115200 / 4
.equ BIT    434
.equ LOW    71
.equ HIGH   41
        setp 0x0B
        setod 0x03
        setm 0x0B
        li r6, 1
        li r1, BIT
        tcfg r1, 3
        li r1, SAMPLE
        rcfg r1, 2, 16

loop:   clr1 0x02            # START
        dlyi HIGH
        clr1 0x01
        li r1, 0x4800        # device 0x48, write
        shl r1, 1
        call write
        call serve
        li r1, reg
        ldw r1, r1
        shl r1, 8
        call write
        call serve
        set1 0x02            # repeated START
        dlyi 4
        dlyi LOW
        set1 0x01
        waitp r6, r6, 0
        dlyi LOW
        clr1 0x02
        dlyi HIGH
        clr1 0x01
        li r1, 0x4880        # read
        shl r1, 1
        call write
        call serve
        li r4, 8             # the reading, into r1
        li r1, 0
rbit:   call clock
        shl r1, 1
        andi r3, 2
        shr r3, 1
        or r1, r3
        addi r4, -1
        jnz rbit
        call clock           # no acknowledge: one byte is enough
        clr1 0x02            # STOP
        dlyi 6
        dlyi LOW
        set1 0x01
        waitp r6, r6, 0
        dlyi HIGH
        set1 0x02
        shl r1, 1            # start bit, data, stop bit
        ori r1, 0x200
        tx r1, 10
        call serve
        call serve
        jmp loop

# ---- 16 samples of the UART input.  `left` counts samples to the middle of the
# next bit, 0 while idle.  `bits` collects them under a marker.
serve:  li r5, left
        ldw r2, r5
        ldw r3, r5, 1
        li r4, 16
        rx r7
each:   and r2, r2
        jnz busy
        mov r0, r7           # idle: a low sample starts a character
        andi r0, 1
        jnz skip
        li r2, 6             # 1.5 bits to the middle of the first
        li r3, 0x100
        jmp skip
busy:   addi r2, -1
        jnz skip
        li r2, 4
        mov r0, r3
        andi r0, 1
        jnz last             # the marker came out: this is the stop bit
        mov r0, r7
        andi r0, 1
        shl r0, 8
        shr r3, 1
        or r3, r0
        jmp skip
last:   shr r3, 1
        stw r3, r5, 2
        li r2, 0
skip:   shr r7, 1
        addi r4, -1
        jnz each
        stw r2, r5
        stw r3, r5, 1
        ret

# ---- one I2C clock, and sending bits 15:8 of r1; see i2c_read.s
clock:  dlyi LOW
        set1 0x01
        waitp r6, r6, 0
        dlyi HIGH
        in r3
        clr1 0x01
        ret
write:  li r4, 8
wbit:   add r1, r1
        jc wone
        clr1 0x02
        jmp wclk
wone:   set1 0x02
wclk:   call clock
        addi r4, -1
        jnz wbit
        set1 0x02
        dlyi 3
        call clock
        ret
left:   .word 0
bits:   .word 0
reg:    .word 0

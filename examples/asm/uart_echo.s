# UART, both directions at once: sends back every byte it receives.
# 8N1 on pin 0 (in) and pin 1 (out).
.equ BIT 434                 # cycles per bit: 115200 baud at 50 MHz
        setp 0x02
        setm 0x02
        li r1, BIT
        tcfg r1, 1           # TX: one bit every BIT cycles
        li r2, 1
        mov r5, r1
        shr r5, 1            # half a bit
next:   waitp r2, r2, 0      # line high (the stop bit)
        waitp r2, r0, 0      # line low: a start bit
        dlyr r5
        rcfg r1, 0, 9        # RX: from the middle of the start bit
        rx r3                # start bit and 8 data bits
        rcfg r0, 0, 1        # RX off
        ori r3, 0x200        # the stop bit; the start bit is there already
        tx r3, 10            # queued while the last one is still leaving
        jmp next

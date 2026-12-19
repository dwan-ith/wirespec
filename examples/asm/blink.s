# Toggle pin 0 every 100 cycles, ten times, then halt.
        setm 0x01
        li r3, 10
loop:   tog1 0x01        # tog1 + dlyi 97 + addi + jnz = 100 cycles
        dlyi 97
        addi r3, -1
        jnz loop
        halt

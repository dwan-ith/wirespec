# SPI mode 0 master: data is shifted out LSB-of-byte order (MSB first), clock
# idle low, sample on the rising edge.  The contract checks setup/hold around
# the clock edge and the clock period.
device spi_mode0 {
  clock 50MHz
  pin sclk out idle 0
  pin mosi out idle 0
  pin cs_n out idle 1
  param HALF = 30
  param DATA = 0xA5

  program {
    drive cs_n 0
    li r1, DATA
    li r2, 8
  bit:
    mov r3, r1
    andi r3, 0x80
    jz zero
    drive mosi 1
    jmp set
  zero:
    drive mosi 0
  set:
    wait HALF
    drive sclk 1
    wait HALF
    drive sclk 0
    wait HALF
    shl r1, 1
    addi r2, -1
    jnz bit
    drive cs_n 1
    halt
  }

  contract {
    data_setup: when rise(sclk) expect stable(mosi) hold 0..20
    clk_period: when rise(sclk) expect rise(sclk) within 95..105
    clk_low:    when fall(sclk) expect low(sclk) hold 0..HALF+8
    cs_active:  when fall(cs_n) expect low(cs_n) hold 0..8
  }
}

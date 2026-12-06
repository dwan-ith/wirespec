# UART transmitter, 8N1, LSB first.
#
# The frame is the single source of truth.  The compiler schedules every edge
# against an absolute cycle deadline and infers one interval rule per visible
# edge.  Change DATA and both the firmware and the monitor change together.
device uart_tx {
  clock 50MHz
  pin tx out idle 1
  param BIT = 434
  param DATA = 0x41

  frame {
    tx = 0 @ 0
    tx = bit(DATA, 0) @ BIT
    tx = bit(DATA, 1) @ 2*BIT
    tx = bit(DATA, 2) @ 3*BIT
    tx = bit(DATA, 3) @ 4*BIT
    tx = bit(DATA, 4) @ 5*BIT
    tx = bit(DATA, 5) @ 6*BIT
    tx = bit(DATA, 6) @ 7*BIT
    tx = bit(DATA, 7) @ 8*BIT
    tx = 1 @ 9*BIT
  }
}

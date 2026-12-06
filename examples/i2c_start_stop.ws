# I2C START and STOP conditions on an open-drain bus.
#
# A pin declared open_drain releases to the external pull-up when its shadow
# value is 1, and pulls low when it is 0.  The monitor qualifier checks that the
# edge happens while the other line is high.
device i2c_start_stop {
  clock 50MHz
  pin sda io idle 1 open_drain
  pin scl io idle 1 open_drain
  param T = 100

  program {
    drive sda 1
    drive scl 1
    wait T

    drive sda 0          # START: SDA falls while SCL is high
    wait T
    drive scl 0
    wait T

    drive scl 1          # SCL rises with SDA low
    wait T
    drive sda 1          # STOP: SDA rises while SCL is high
    wait T
    halt
  }

  contract {
    start_cond: when fall(sda) qual=high(scl) expect low(sda) hold 0..T/2
    stop_cond:  when rise(sda) qual=high(scl) expect high(sda) hold 0..T/2
  }
}

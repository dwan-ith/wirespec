# A deliberate I2C violation: SDA changes while SCL is high.
#
# The monitor's "stable" expectation records the pin state at the trigger and
# flags any change inside the hold window.  This is the rule a naive in-program
# EXPECT cannot express, because it is a negative obligation.
device i2c_glitch {
  clock 50MHz
  pin sda io idle 1 open_drain
  pin scl io idle 1 open_drain
  param T = 50

  program {
    drive sda 1
    drive scl 1
    wait T

    drive sda 0          # legal START
    wait T
    drive scl 0
    wait T

    drive scl 1
    wait T
    drive sda 1          # illegal: SDA changes while SCL is high
    wait T
    halt
  }

  contract {
    sda_stable: when rise(scl) expect stable(sda) hold 0..2*T
  }
}

from pyb import Pin, Timer


class MotorDriver:

    def __init__(self, pwm_pin: Pin, dir_pin: Pin,
                 nslp_pin: Pin, tim: Timer, chan: int, direction=1):

        if direction not in (-1, 1):
            raise ValueError('Motor direction must be -1 or 1')
        self._direction = direction
        # Store a copy of each input parameter as an attribute
        self._dir_pin = Pin(dir_pin, mode=Pin.OUT_PP)
        self._nslp_pin = Pin(nslp_pin, mode=Pin.OUT_PP, value=0)

        self._pwm_chan = tim.channel(
            chan,
            pin=pwm_pin,
            mode=Timer.PWM,
            pulse_width_percent=0
        )

    def enable(self):
        self._pwm_chan.pulse_width_percent(0)
        self._nslp_pin.high()

    def disable(self):
        self._pwm_chan.pulse_width_percent(0)
        self._nslp_pin.low()

    def set_effort(self, effort: float):

        if not -100 <= effort <= 100:
            self.disable()
            raise ValueError("Duty cycle must be between -100 and 100")

        effort *= self._direction

        if effort < 0:
            self._dir_pin.low()
            self._pwm_chan.pulse_width_percent(
                min(100, abs(effort))
            )
            return

        if effort > 0:
            self._dir_pin.high()
            self._pwm_chan.pulse_width_percent(
                min(100, abs(effort))
            )
            return

        else:
            self._pwm_chan.pulse_width_percent(0)



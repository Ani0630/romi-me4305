from math import isfinite

class ClosedLoop:
    def __init__(self, kp=0.0, ki=0.0, minimum=-1.0, maximum=1.0):
        self.integral = 0.0
        self.configure(kp, ki, minimum, maximum)

    def configure(self, kp, ki, minimum, maximum):
        if not all(isfinite(x) for x in (kp, ki, minimum, maximum)):
            raise ValueError('Controller settings must be finite')
        if kp < 0 or ki < 0 or minimum >= maximum:
            raise ValueError('Invalid controller settings')
        self.kp = kp
        self.ki = ki
        self.minimum = minimum
        self.maximum = maximum
        self.reset()

    def update(self, setpoint, measurement, dt):
        if not all(isfinite(x) for x in (setpoint, measurement, dt)):
            raise ValueError('Controller inputs must be finite')
        if dt <= 0:
            raise ValueError('dt must be positive')
        error = setpoint - measurement
        proportional = self.kp * error
        candidate_integral = self.integral + error * dt
        candidate_voltage = proportional + self.ki * candidate_integral
        if not all(isfinite(x) for x in (error, proportional, candidate_integral, candidate_voltage)):
            raise ValueError('Invalid controller calculation')
        saturated_high = candidate_voltage > self.maximum and error > 0
        saturated_low = candidate_voltage < self.minimum and error < 0
        if not (saturated_high or saturated_low):
            self.integral = candidate_integral
        voltage = proportional + self.ki * self.integral
        if not isfinite(voltage):
            raise ValueError('Invalid controller output')
        return max(self.minimum, min(self.maximum, voltage))

    def reset(self):
        self.integral = 0.0

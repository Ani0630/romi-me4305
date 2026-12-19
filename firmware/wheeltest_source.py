from array import array
from math import ceil, isfinite, pi
from time import ticks_us
import gc


def _prepare(self):
    self.motor.disable()
    self.controller.reset()
    self.data['count'] = 0
    self.data['error'] = ''
    self.data['status'] = 'RUNNING'
    self.ready_flag[0] = False
    self.settings = dict(self.config)
    self.settings.update(self.request)
    self.settings['encoder_sign'] = self.encoder_sign
    self.settings['step_time_s'] = 0.0
    self.settings['velocity_units'] = 'rad/s'
    self.settings['voltage_units'] = 'V'
    self.settings['time_units'] = 's'
    self.data['config'] = self.settings
    s = self.settings

    for key in ('battery_V', 'voltage_min_V', 'voltage_max_V',
                'motor_period_ms', 'duration_s', 'prep_s',
                'counts_per_rev', 'duty_pct', 'setpoint_rad_s', 'kp', 'ki'):
        if not isfinite(s[key]):
            raise ValueError('Invalid ' + key)
    if s['battery_V'] <= 0:
        raise ValueError('Set BATTERY_VOLTAGE in main.py before testing')
    if not -s['battery_V'] <= s['voltage_min_V'] < s['voltage_max_V'] <= s['battery_V']:
        raise ValueError('Invalid voltage limits')
    if s['motor_period_ms'] <= 0 or s['duration_s'] <= 0 or s['prep_s'] < 0:
        raise ValueError('Invalid test timing')
    if s['counts_per_rev'] <= 0 or self.encoder_sign not in (-1, 1):
        raise ValueError('Invalid encoder settings')
    if s['mode'] not in ('OPEN', 'P', 'PI'):
        raise ValueError('Invalid control mode')
    if not -100 <= s['duty_pct'] <= 100:
        raise ValueError('Invalid duty cycle')
    if not -50 <= s['setpoint_rad_s'] <= 50 or not 0 <= s['kp'] <= 20 or not 0 <= s['ki'] <= 20:
        raise ValueError('Invalid controller settings')
    needed = int(ceil(s['duration_s'] * 1000 / s['motor_period_ms'])) + 3
    if needed > self.capacity:
        raise ValueError('Restart after changing test timing')

    #allocate before enabling the motor, never inside its control loop
    gc.collect()
    zeros = [0] * self.capacity
    for key in ('time', 'velocity', 'voltage'):
        self.data[key] = array('f', zeros)
    self.data['position'] = array('l', zeros)
    del zeros
    gc.collect()
    self.controller.configure(s['kp'], s['ki'] if s['mode'] == 'PI' else 0.0,
                              s['voltage_min_V'], s['voltage_max_V'])
    self.velocity_scale = self.encoder_sign * 2 * pi / s['counts_per_rev']
    self.duration_us = int(ceil(s['duration_s'] * 1000000))
    self.prep_us = int(ceil(s['prep_s'] * 1000000))
    self.prep_time = ticks_us()
    self.state = self.S2_PREP


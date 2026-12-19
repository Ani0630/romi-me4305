from math import ceil, isfinite, pi
from time import ticks_us, ticks_diff
import gc


class TaskMotor:

    S0_INIT = 0
    S1_WAIT = 1
    S2_PREP = 2
    S3_RUN = 3
    S4_READY = 4
    S5_FOLLOW = 5

    def __init__(self, motor, encoder, controller, start_flag, ready_flag,
                 data, exit_flag, request, config, encoder_sign=1,
                 line=None, side=0):
        self.motor = motor
        self.encoder = encoder
        self.controller = controller
        self.start_flag = start_flag
        self.ready_flag = ready_flag
        self.data = data
        self.exit_flag = exit_flag
        self.request = request
        self.config = config
        self.encoder_sign = encoder_sign
        self.line, self.side = line, side
        self.state = self.S0_INIT
        self.start_time = 0
        self.prep_time = 0
        self.prev_control_time = 0
        self.filtered_velocity = 0.0
        self.commanded_setpoint = 0.0
        self.velocity_filter_ready = False
        self.settings = {}

        #standalone wheel logs are only needed during l, r, or b tests
        duration = config['duration_s']
        period = config['motor_period_ms']
        if isfinite(duration) and isfinite(period) and duration > 0 and period > 0:
            self.capacity = int(ceil(duration * 1000 / period)) + 3
        else:
            self.capacity = 3
        for key in ('time', 'velocity', 'voltage', 'position'):
            data[key] = ()
        data['count'] = 0
        data['status'] = 'IDLE'
        data['error'] = ''
        data['config'] = {}

    def _prepare(self):
        # Only standalone wheel step tests need this setup and its sample buffers.
        from wheeltest import _prepare
        _prepare(self)

    def _command(self, velocity, dt):
        s = self.settings
        if s['mode'] in ('P', 'PI'):
            voltage = self.controller.update(s['setpoint_rad_s'], velocity, dt)
        else:
            voltage = s['duty_pct'] * s['battery_V'] / 100
            voltage = max(s['voltage_min_V'], min(s['voltage_max_V'], voltage))
        self.motor.set_effort(100 * voltage / s['battery_V'])
        return voltage

    def _record(self, time_s, position, velocity, voltage):
        i = self.data['count']
        if i >= self.capacity:
            raise RuntimeError('Sample buffer full')
        self.data['time'][i] = time_s
        self.data['position'][i] = position
        self.data['velocity'][i] = velocity
        self.data['voltage'][i] = voltage
        self.data['count'] = i + 1

    def _finish(self, status, error=''):
        self.motor.disable()
        self.controller.reset()
        self.start_flag[0] = False
        self.ready_flag[0] = True
        self.data['status'] = status
        self.data['error'] = error
        self.state = self.S4_READY

    def _follow(self):
        if self.state != self.S5_FOLLOW:
            alpha = self.config['velocity_filter_alpha']
            accel_limit = self.config['wheel_accel_limit_rad_s2']
            if (not isfinite(alpha) or not 0 < alpha <= 1
                    or not isfinite(accel_limit) or accel_limit <= 0):
                raise ValueError('Invalid wheel smoothing settings')
            self.controller.configure(self.line['wheel_kp'], self.line['wheel_ki'],
                                      self.config['voltage_min_V'], self.config['voltage_max_V'])
            self.velocity_scale = self.encoder_sign * 2 * pi / self.config['counts_per_rev']
            self.encoder.zero()
            self.filtered_velocity = 0.0
            self.commanded_setpoint = 0.0
            self.velocity_filter_ready = False
            self.garage_reverse_feedback = False
            self.motor.enable()
            self.line['motor_running'][self.side] = True
            self.state = self.S5_FOLLOW
        if ticks_diff(ticks_us(), self.line['stamp_us']) > self.config['line_timeout_ms'] * 1000:
            raise RuntimeError('Line setpoints are stale')
        self.encoder.update()
        raw_velocity = self.velocity_scale * self.encoder.get_velocity()
        if not isfinite(raw_velocity):
            raise ValueError('Invalid encoder velocity')
        if self.velocity_filter_ready:
            alpha = self.config['velocity_filter_alpha']
            self.filtered_velocity += alpha * (raw_velocity - self.filtered_velocity)
        else:
            self.filtered_velocity = raw_velocity
            self.velocity_filter_ready = True
        velocity = self.filtered_velocity
        if 'wheel_velocity' in self.line:
            self.line['wheel_velocity'][self.side] = velocity
            self.line['velocity_stamp_us'][self.side] = ticks_us()
            self.line['velocity_valid'][self.side] = True
        setpoint = self.line['setpoints'][self.side]
        if (not isfinite(setpoint)
                or abs(setpoint) > self.config['wheel_max_rad_s']):
            raise ValueError('Invalid line wheel setpoint')
        reverse_feedback = self.line.get('garage_reverse_feedback', False)
        if reverse_feedback != self.garage_reverse_feedback:
            self.controller.reset()
            self.garage_reverse_feedback = reverse_feedback
        if setpoint * self.commanded_setpoint < 0:
            self.controller.reset()
            self.commanded_setpoint = 0.0
        dt = self.encoder.dt
        if not isfinite(dt) or dt <= 0:
            raise ValueError('Invalid wheel controller dt')
        if reverse_feedback == 'zero_pwm':
            # Garage exit recovery keeps sampling both encoders with no drive.
            self.commanded_setpoint = 0.0
            self.motor.set_effort(0.0)
            return
        if reverse_feedback and setpoint == 0.0:
            # Brake against measured motion as soon as the stripe is seen.
            self.commanded_setpoint = 0.0
            self.controller.reset()
        else:
            max_change = self.config['wheel_accel_limit_rad_s2'] * dt
            change = setpoint - self.commanded_setpoint
            change = max(-max_change, min(max_change, change))
            self.commanded_setpoint += change
        if self.commanded_setpoint < 0 and not reverse_feedback:
            self.controller.reset()
            voltage = self.line['wheel_kp'] * self.commanded_setpoint
            voltage = max(self.config['voltage_min_V'],
                          min(self.config['voltage_max_V'], voltage))
        else:
            voltage = self.controller.update(self.commanded_setpoint, velocity, dt)
        self.motor.set_effort(100 * voltage / self.config['battery_V'])

    def run(self):
        while True:
            try:
                if self.exit_flag[0]:
                    self.motor.disable()
                    if self.line is not None:
                        self.line['motor_running'][self.side] = False
                        if 'velocity_valid' in self.line:
                            self.line['velocity_valid'][self.side] = False
                    self.start_flag[0] = False
                    if self.state in (self.S2_PREP, self.S3_RUN):
                        self._finish('ABORTED')

                elif self.line is not None and self.line['active']:
                    self._follow()

                elif self.state == self.S5_FOLLOW:
                    self.motor.disable()
                    self.controller.reset()
                    self.line['motor_running'][self.side] = False
                    if 'velocity_valid' in self.line:
                        self.line['velocity_valid'][self.side] = False
                    self.state = self.S1_WAIT

                elif self.state == self.S0_INIT:
                    self.motor.disable()
                    self.start_flag[0] = False
                    self.ready_flag[0] = False
                    self.state = self.S1_WAIT

                elif self.state == self.S1_WAIT:
                    if self.start_flag[0]:
                        self._prepare()

                elif self.state == self.S2_PREP:
                    if ticks_diff(ticks_us(), self.prep_time) >= self.prep_us:
                        self.encoder.zero()
                        self.start_time = ticks_us()
                        self.motor.enable()
                        self.prev_control_time = self.start_time
                        voltage = self._command(0.0, self.settings['motor_period_ms'] / 1000.0)
                        self._record(0.0, 0, 0.0, voltage)
                        self.state = self.S3_RUN

                elif self.state == self.S3_RUN:
                    if self.data['count'] >= self.capacity:
                        raise RuntimeError('Sample buffer full')
                    self.encoder.update()
                    elapsed = ticks_diff(ticks_us(), self.start_time)
                    position = self.encoder_sign * self.encoder.get_position()
                    velocity = self.velocity_scale * self.encoder.get_velocity()
                    if not isfinite(velocity):
                        raise ValueError('Invalid encoder velocity')
                    if elapsed >= self.duration_us:
                        self.motor.disable()
                        self._record(elapsed / 1000000, position, velocity, 0.0)
                        self._finish('COMPLETE')
                    else:
                        now = ticks_us()
                        dt = ticks_diff(now, self.prev_control_time) / 1000000.0
                        if not isfinite(dt) or dt <= 0:
                            raise ValueError('Invalid controller dt')
                        self.prev_control_time = now
                        voltage = self._command(velocity, dt)
                        self._record(elapsed / 1000000, position, velocity, voltage)

                # Wait until the user task finishes sending the data.
                elif self.state == self.S4_READY:
                    if not self.ready_flag[0]:
                        #the user task has sent this log; reclaim it for i/n
                        for key in ('time', 'velocity', 'voltage', 'position'):
                            self.data[key] = ()
                        self.data['count'] = 0
                        self.settings.clear()
                        gc.collect()
                        self.state = self.S1_WAIT

            except Exception as error:
                self._finish('FAILED', str(error))
                if self.line is not None:
                    self.line['motor_running'][self.side] = False
                    if 'velocity_valid' in self.line:
                        self.line['velocity_valid'][self.side] = False
                    self.line['active'] = False
                    self.line['fault'] = str(error)
                    self.exit_flag[0] = True

            yield self.state

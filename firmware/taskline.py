from array import array
from math import ceil, isfinite
from time import ticks_us, ticks_diff
import gc
from line_sensor import SAMPLES, SAMPLE_RATE


LINE_HEADER = 'time_s,centroid_mm,total_weight,left_setpoint_rad_s,right_setpoint_rad_s'


class TaskLine:
    WAIT, PREP, RUN, STOPPING, READY = range(5)
    MODES = ('P', 'CHECK')
    LOG_RESERVE = 3

    def __init__(self, sensor, shared, data, exit_flag, config, calibration):
        self.sensor, self.shared, self.data = sensor, shared, data
        self.exit_flag, self.config = exit_flag, config
        self.calibration = calibration
        self.state = self.WAIT
        #bound logging memory independently of the selected run duration
        self.capacity = 48
        gc.collect()
        zeros = [0.0] * self.capacity
        for key in ('time', 'centroid', 'weight', 'left', 'right'):
            data[key] = array('f', zeros)
        del zeros
        gc.collect()
        data.update(count=0, status='IDLE', error='', config={})
        self.started = 0
        self.prepared = 0
        self.next_log_us = 0
        self.last_centroid = None
        self.filtered_centroid = None
        self.last_weight = 0.0
        self.settings = {}
        self.force_log = False

    def prepare(self, overrides=None):
        #reuse the previous settings after its log has finished printing
        s = self.settings
        s.clear()
        gc.collect()
        s.update(self.config)
        for key in ('base_rad_s', 'line_kp', 'duration_s', 'wheel_kp', 'wheel_ki', 'mode'):
            s[key] = self.shared[key]
        if overrides:
            s.update(overrides)
        for key in ('base_rad_s', 'line_kp', 'duration_s', 'wheel_kp', 'wheel_ki',
                    'line_filter_alpha'):
            if not isfinite(s[key]):
                raise ValueError('Invalid line setting: ' + key)
        if not (0 < s['base_rad_s'] <= s['wheel_max_rad_s']
                and 0 <= s['line_kp'] <= 1 and 0 <= s['wheel_kp'] <= 20
                and 0 <= s['wheel_ki'] <= 20
                and 0 < s['line_filter_alpha'] <= 1
                and 0.2 <= s['duration_s'] <= s['line_max_seconds']
                and s['mode'] in self.MODES):
            raise ValueError('Line settings out of range')
        #long runs save fewer points; steering still updates every 20 ms
        minimum_ms = s['duration_s'] * 1000 / (self.capacity - self.LOG_RESERVE)
        log_ms = int(ceil(minimum_ms / s['line_period_ms'])) * s['line_period_ms']
        s['line_log_period_ms'] = max(s['line_log_period_ms'], log_ms)
        s['line_log_capacity'] = self.capacity
        #assign directly instead of building a temporary keyword dictionary
        s['time_units'] = 's'
        s['centroid_units'] = 'mm'
        s['velocity_units'] = 'rad/s'
        s['line_gain_units'] = '(rad/s)/mm'
        s['centroid_sign'] = 'left_positive'
        s['adc_samples'] = SAMPLES
        s['adc_rate_Hz'] = SAMPLE_RATE
        s['adc_timer'] = 6
        s['max_adc_batch_us'] = 0
        s['max_adc_read_us'] = 0
        s['max_centroid_us'] = 0
        s['calibration_file'] = 'line_calibration.json'
        s['channel1_left'] = self.calibration['channel1_left']
        s['sensor_pins'] = ','.join('P' + p for p in self.sensor.pin_names)
        #the user task formats these existing lists after the motors stop
        s['calibration_white'] = self.calibration['white']
        s['calibration_black'] = self.calibration['black']
        self.data.update(count=0, status='RUNNING', error='', config=s)
        self.shared['ready_flag'][0] = False
        self.shared['active'] = False
        self.shared['setpoints'][0] = self.shared['setpoints'][1] = 0.0
        self.filtered_centroid = None
        self.force_log = False
        #reclaim setup garbage while the motors are still disabled
        gc.collect()
        self.prepared = ticks_us()
        self.state = self.PREP

    def sample(self):
        before = ticks_us()
        readings = self.sensor.read_raw()
        after_read = ticks_us()
        centroid = self.sensor.centroid(readings)
        after_centroid = ticks_us()
        elapsed = ticks_diff(after_centroid, before)
        self.settings['max_adc_batch_us'] = max(self.settings['max_adc_batch_us'], elapsed)
        self.settings['max_adc_read_us'] = max(self.settings['max_adc_read_us'],
                                              ticks_diff(after_read, before))
        self.settings['max_centroid_us'] = max(self.settings['max_centroid_us'],
                                              ticks_diff(after_centroid, after_read))
        if elapsed > self.settings['line_period_ms'] * 1000:
            raise RuntimeError('Sensor batch exceeded line task period')
        if centroid is not None and (not isfinite(centroid) or abs(centroid) > 24.001):
            raise ValueError('Invalid centroid')
        centroid = self.smooth_centroid(centroid)
        self.last_centroid = centroid
        self.last_weight = self.sensor.total_weight
        if not isfinite(self.last_weight):
            raise ValueError('Invalid sensor weight')
        return centroid

    def smooth_centroid(self, centroid):
        if centroid is None:
            return None
        if self.filtered_centroid is None:
            self.filtered_centroid = centroid
        else:
            alpha = self.settings['line_filter_alpha']
            self.filtered_centroid += alpha * (centroid - self.filtered_centroid)
        return self.filtered_centroid

    def steer(self, centroid):
        s = self.settings
        correction = max(-s['steering_limit_rad_s'],
                         min(s['steering_limit_rad_s'], s['line_kp'] * centroid))
        #left-positive centroid makes the right wheel faster
        self.shared['setpoints'][0] = max(0.0, min(s['wheel_max_rad_s'], s['base_rad_s'] - correction))
        self.shared['setpoints'][1] = max(0.0, min(s['wheel_max_rad_s'], s['base_rad_s'] + correction))
        self.shared['stamp_us'] = ticks_us()
        self.shared['active'] = s['mode'] == 'P'

    def record(self, elapsed_us):
        n = self.data['count']
        if n >= self.capacity:
            raise RuntimeError('Line sample buffer full')
        self.data['time'][n] = elapsed_us / 1000000
        self.data['centroid'][n] = float('nan') if self.last_centroid is None else self.last_centroid
        self.data['weight'][n] = self.last_weight
        self.data['left'][n], self.data['right'][n] = self.shared['setpoints']
        self.data['count'] = n + 1

    def start(self, centroid):
        if centroid is None:
            self.finish('NO_LINE', 'Zero total sensor weight')
        else:
            self.steer(centroid)

    def control(self, centroid, elapsed):
        if centroid is None:
            self.finish('NO_LINE', 'Zero total sensor weight')
        elif elapsed >= self.settings['duration_s'] * 1000000:
            self.finish('COMPLETE')
        else:
            self.steer(centroid)

    def finish(self, status, error=''):
        self.shared['active'] = False
        self.shared['setpoints'][0] = self.shared['setpoints'][1] = 0.0
        self.shared['start_flag'][0] = False
        self.data['status'], self.data['error'] = status, error
        self.state = self.STOPPING

    def run(self):
        while True:
            try:
                if self.exit_flag[0]:
                    if self.state in (self.PREP, self.RUN):
                        self.finish('ABORTED')
                elif self.state == self.WAIT:
                    if self.shared['start_flag'][0]:
                        self.prepare()
                elif self.state == self.PREP:
                    if ticks_diff(ticks_us(), self.prepared) >= self.settings['prep_s'] * 1000000:
                        centroid = self.sample()
                        self.started = ticks_us()
                        self.next_log_us = self.settings['line_log_period_ms'] * 1000
                        self.state = self.RUN
                        self.start(centroid)
                        self.record(0)
                elif self.state == self.RUN:
                    centroid = self.sample()
                    elapsed = ticks_diff(ticks_us(), self.started)
                    self.control(centroid, elapsed)
                    if self.state != self.RUN or self.force_log or elapsed >= self.next_log_us:
                        self.record(elapsed)
                        self.force_log = False
                        if elapsed >= self.next_log_us:
                            self.next_log_us += self.settings['line_log_period_ms'] * 1000
                elif self.state == self.STOPPING:
                    #wait for both motor tasks to disable before sending data
                    if not any(self.shared['motor_running']):
                        self.shared['ready_flag'][0] = True
                        self.state = self.READY
                elif self.state == self.READY:
                    if not self.shared['ready_flag'][0]:
                        self.state = self.WAIT
            except Exception as error:
                self.finish('FAILED', str(error))
                self.shared['fault'] = str(error)
                self.exit_flag[0] = True
            yield self.state

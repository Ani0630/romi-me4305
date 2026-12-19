from time import ticks_ms, ticks_diff
from taskline import LINE_HEADER
from lanestates import LANE_HEADER, STAGE_NAMES, SURFACE_NAMES

HEADER = 'time_s,setpoint_rad_s,velocity_rad_s,voltage_V,position_counts,duty_pct'

def metadata_chunks(config):
    # Keep the serial lines intact without formatting both a whole calibration
    # array and its header in memory at the same time.
    for key in config:
        value = config[key]
        if isinstance(value, (list, tuple)):
            is_list = isinstance(value, list)
            yield '# {}={}'.format(key, '[' if is_list else '(')
            for i in range(len(value)):
                yield (', ' if i else '') + repr(value[i])
            if not is_list and len(value) == 1:
                yield ','
            yield ']\r\n' if is_list else ')\r\n'
        else:
            yield '# {}={}\r\n'.format(key, value)


class TaskUser:
    INIT, HELP, WAIT, NUMBER, PRINT, EXIT = range(6)

    def __init__(self, vcp, left_start, right_start, left_ready, right_ready,
                 left_data, right_data, exit_flag, left_request, right_request,
                 line=None, line_data=None, go_button=None):
        self.vcp = vcp
        self.starts = [left_start, right_start]
        self.ready = [left_ready, right_ready]
        self.data = [left_data, right_data]
        self.requests = [left_request, right_request]
        self.exit_flag = exit_flag
        self.line = line
        self.go_button = go_button
        self.button_idle = go_button.value() if go_button else 0
        self.button_down = False
        self.button_last_ms = ticks_ms()
        if line is not None:
            self.starts.append(line['start_flag'])
            self.ready.append(line['ready_flag'])
            self.data.append(line_data)
        self.mode = 'OPEN'
        self.duty = 30.0
        self.setpoint = left_request['setpoint_rad_s']
        self.kp = left_request['kp']
        self.ki = left_request.get('ki', 0.0)
        self.state = self.INIT
        self.pending = b''
        self.last_tx = ticks_ms()
        self.rx = bytearray()
        self.rx_error = False
        self.chars = []
        self.invalid = False
        self.field = 'd'
        self.index = 0
        self.which = 0
        self.phase = 0
        self.keys = []
        self.meta_index = 0
        self.active = ()
        self.closing = False
        self.exit_started = 0
        self.connected_once = False
        self.detached_run = False
        self.menu = [
            'ME 4305 Romi Velocity Test Interface',
            'h/H - Help', 'o/O - Open-loop mode', 'c/C - P control mode',
            'm/M - PI control mode',
            'd/D - Enter duty cycle [-100, 100] %',
            'v/V - Enter velocity [-50, 50] rad/s',
            'p/P - Enter Kp [0, 20] V/(rad/s)',
            'k/K - Enter wheel Ki [0, 20] V/rad',
            'l/L - Test left motor', 'r/R - Test right motor',
            'b/B - Test both motors with the same settings',
            'x/X - Print a completed untethered-run log',
            'e/E - Exit safely (also during numeric entry or a test)',
            'Commands: no Enter. Numeric entry: Enter. Ctrl+C: stop.',
            'READY']
        if line is not None:
            self.menu[-1:-1] = [
                'a/A - Enter line base speed (0, 5] rad/s',
                'g/G - Enter line Kp [0, 1] (rad/s)/mm',
                't/T - Enter line run duration [0.2, 180] s',
                's/S - Sensor/steering check, motors disabled',
                'f/F - Follow line for the selected duration',
                'i/I - IMU and surface check, motors disabled (duration from t)',
                'n/N - Lab 7 lane change; settings in main.py',
                'Line defaults: see main.py; wheel Kp 1.5, wheel Ki 0.5']

    def start_lane(self):
        self.active = (2,)
        self.line['mode'] = 'LANE'
        self.line['wheel_kp'] = self.kp
        self.line['wheel_ki'] = self.ki
        self.line['start_flag'][0] = True
        self.queue('START line,LANE\r\n')

    def queue(self, text):
        self.pending = text.encode()
        self.last_tx = ticks_ms()

    def busy(self):
        if self.active:
            return True
        for flag in self.starts:
            if flag[0]:
                return True
        for flag in self.ready:
            if flag[0]:
                return True
        return False

    def all_ready(self):
        #polled frequently while running; avoid a new generator each time
        for i in self.active:
            if not self.ready[i][0]:
                return False
        return True

    def stop(self):
        if self.state == self.EXIT:
            return
        self.exit_flag[0] = True
        self.exit_started = ticks_ms()
        message = '\r\n'
        if self.line is not None and self.line['fault']:
            message += 'ERROR control: ' + self.line['fault'] + '\r\n'
        for i in self.active:
            name = ('left', 'right', 'line')[i]
            count = self.index if self.state == self.PRINT and self.which == i else 0
            message += 'END {},ABORTED,{}\r\n'.format(name, count)
        self.queue(message + 'EXIT requested\r\n')
        self.state = self.EXIT

    def poll(self):
        #Read before sending so a blocked output cannot hide a stop command.
        count = self.vcp.any()
        if count:
            raw = self.vcp.read(min(count, 32))
            if raw:
                for ch in raw:
                    if ch in (3, 69, 101):
                        self.stop()
                        return
                    if not self.rx_error:
                        if len(self.rx) < 64:
                            self.rx.append(ch)
                        else:
                            self.rx = bytearray()
                            self.rx_error = True

    def number(self, ch):
        if ch in '\r\n':
            value = None
            if not self.invalid and any('0' <= c <= '9' for c in self.chars):
                try:
                    value = float(''.join(self.chars))
                except ValueError:
                    pass
            low, high = {'d': (-100, 100), 'v': (-50, 50), 'p': (0, 20), 'k': (0, 20),
                         'a': (0, 5), 'g': (0, 1), 't': (0.2, 120)}[self.field]
            label = {'d': 'DUTY', 'v': 'SETPOINT', 'p': 'KP', 'k': 'KI',
                     'a': 'BASE', 'g': 'LINE_KP', 't': 'DURATION'}[self.field]
            if (value is not None and low <= value <= high
                    and not (self.field == 'a' and value == 0)):
                if self.field == 'd':
                    self.duty = value
                elif self.field == 'v':
                    self.setpoint = value
                elif self.field == 'p':
                    self.kp = value
                elif self.field == 'k':
                    self.ki = value
                else:
                    key = {'a': 'base_rad_s', 'g': 'line_kp', 't': 'duration_s'}[self.field]
                    self.line[key] = value
                message = '{} {}'.format(label, value)
            elif not self.chars and not self.invalid:
                message = 'UNCHANGED'
            else:
                message = 'ERROR invalid/incomplete/out-of-range entry; setting unchanged'
            self.queue('\r\n' + message + '\r\nREADY\r\n')
            self.state = self.WAIT
        elif ch in ('\x7f', '\x08'):
            if self.chars:
                self.chars.pop()
                self.queue('\b \b')
        elif (('0' <= ch <= '9') or (ch in '+-' and not self.chars)
              or (ch == '.' and '.' not in self.chars)):
            if len(self.chars) < 16:
                self.chars.append(ch)
                self.queue(ch)
            else:
                self.invalid = True
                self.queue('\a')
        else:
            #Reject the whole entry so 3a5 cannot become 35.
            self.invalid = True
            self.queue('\a')

    def run(self):
        while True:
            connected = self.vcp.isconnected()
            if connected:
                self.connected_once = True
            elif self.active:
                self.detached_run = True

            self.poll()
            pressed = bool(self.go_button and
                           self.go_button.value() != self.button_idle)
            if pressed and not self.button_down:
                now = ticks_ms()
                if ticks_diff(now, self.button_last_ms) >= 250:
                    self.button_last_ms = now
                    if self.busy():
                        self.stop()
                    elif self.line is not None:
                        self.start_lane()
            self.button_down = pressed
            if self.exit_flag[0] and self.state != self.EXIT:
                self.stop()
            if self.state == self.EXIT:
                if (not self.pending or not connected
                        or ticks_diff(ticks_ms(), self.exit_started) >= 250):
                    raise SystemExit

            #Keep unsent bytes for the next task iteration.
            if self.pending:
                if connected:
                    count = self.vcp.send(self.pending[:64], timeout=0) or 0
                    if count:
                        self.pending = self.pending[count:]
                        self.last_tx = ticks_ms()
                        if not self.pending and self.closing:
                            self.active = tuple(i for i in self.active if i != self.which)
                            self.closing = False
                    elif (self.state != self.EXIT
                          and ticks_diff(ticks_ms(), self.last_tx) > 5000):
                        self.stop()
                else:
                    # Status text has no destination while untethered.  Drop
                    # it so the task can continue monitoring run completion;
                    # recorded data remains in its fixed arrays.
                    self.pending = b''
                    self.last_tx = ticks_ms()
                yield self.state
                continue

            if self.rx_error:
                self.rx_error = False
                self.chars = []
                self.invalid = False
                if self.busy():
                    self.queue('ERROR input overflow; test unchanged\r\n')
                else:
                    self.state = self.WAIT
                    self.queue('ERROR input overflow; settings unchanged\r\nREADY\r\n')
                yield self.state
                continue

            ch = None
            if self.rx:
                ch = chr(self.rx[0])
                self.rx = self.rx[1:]
            if self.state == self.NUMBER:
                if ch is not None:
                    self.number(ch)
            elif self.state == self.INIT:
                self.index = 0
                self.state = self.HELP
            elif self.state == self.HELP:
                if self.index < len(self.menu):
                    self.queue(self.menu[self.index] + '\r\n')
                    self.index += 1
                    if self.index == len(self.menu):
                        self.state = self.WAIT
                else:
                    self.state = self.WAIT
            elif self.state == self.PRINT:
                if ch is not None and ch not in '\r\n':
                    self.queue('BUSY\r\n')
                    yield self.state
                    continue
                name = ('left', 'right', 'line')[self.which]
                data = self.data[self.which]
                config = data['config']
                if self.phase == 0:
                    self.queue('BEGIN {},{}\r\n'.format(name, config.get('mode', self.mode)))
                    self.phase = 1
                elif self.phase == 1:
                    for chunk in self.keys:
                        self.queue(chunk)
                        break
                    else:
                        self.keys = None
                        self.phase = 2
                        if data.get('error'):
                            self.queue('# error={}\r\n'.format(data['error']))
                elif self.phase == 2:
                    header = HEADER
                    if self.which == 2:
                        header = LANE_HEADER if config['mode'] in ('LANE', 'IMU_CHECK') else LINE_HEADER
                    self.queue(header + '\r\n')
                    self.phase = 3
                elif self.index < data['count']:
                    n = self.index
                    if self.which == 2:
                        if config['mode'] in ('LANE', 'IMU_CHECK'):
                            self.queue(('{:.6f},{},{:.6f},{:.6f},{:.6f},'
                                        '{:.6f},{:.6f},{:.6f},{},{},'
                                        '{:.6f},{:.6f}\r\n').format(
                                data['time'][n], STAGE_NAMES[data['stage'][n]],
                                data['yaw'][n], data['rate'][n],
                                data['lateral'][n], data['speed'][n], data['centroid'][n],
                                data['weight'][n],
                                data['black_count'][n], SURFACE_NAMES[data['surface'][n]],
                                data['left'][n], data['right'][n]))
                        else:
                            self.queue('{:.6f},{:.6f},{:.6f},{:.6f},{:.6f}\r\n'.format(
                                data['time'][n], data['centroid'][n], data['weight'][n],
                                data['left'][n], data['right'][n]))
                    else:
                        setpoint = config['setpoint_rad_s'] if config['mode'] in ('P', 'PI') else 0.0
                        voltage = data['voltage'][n]
                        battery = config['battery_V']
                        duty = 100.0 * voltage / battery if battery > 0 else 0.0
                        self.queue('{:.6f},{:.6f},{:.6f},{:.6f},{},{:.6f}\r\n'.format(
                            data['time'][n], setpoint, data['velocity'][n], voltage,
                            data['position'][n], duty))
                    self.index += 1
                else:
                    self.queue('END {},{},{}\r\nREADY\r\n'.format(
                        name, data['status'], self.index))
                    self.ready[self.which][0] = False
                    self.closing = True
                    self.state = self.WAIT
            elif self.state == self.WAIT:
                if self.active and self.all_ready():
                    if not self.detached_run or (ch is not None and ch.lower() == 'x'):
                        self.detached_run = False
                        self.which = self.active[0]
                        self.index = self.phase = self.meta_index = 0
                        # The run and motor shutdown are complete before export.
                        import gc
                        gc.collect()
                        self.keys = metadata_chunks(self.data[self.which]['config'])
                        self.state = self.PRINT
                    elif ch is not None and ch not in '\r\n':
                        self.queue('LOG READY - press X to print\r\n')
                elif ch is not None and ch not in '\r\n':
                    cmd = ch.lower()
                    if self.busy():
                        self.queue('BUSY\r\n')
                    elif cmd == 'h':
                        self.index = 0
                        self.state = self.HELP
                    elif cmd in ('o', 'c', 'm'):
                        self.mode = {'o': 'OPEN', 'c': 'P', 'm': 'PI'}[cmd]
                        self.queue('MODE {}\r\nREADY\r\n'.format(self.mode))
                    elif cmd in ('d', 'v', 'p', 'k') or (self.line is not None and cmd in ('a', 'g', 't')):
                        self.chars = []
                        self.invalid = False
                        self.field = cmd
                        self.state = self.NUMBER
                        prompt = {'d': 'Enter duty cycle [%]:',
                                  'v': 'Enter velocity [rad/s]:',
                                  'p': 'Enter Kp [V/(rad/s)]:',
                                  'k': 'Enter Ki [V/rad]:',
                                  'a': 'Enter line base speed [rad/s]:',
                                  'g': 'Enter line Kp [(rad/s)/mm]:',
                                  't': 'Enter line duration [s]:'}[cmd]
                        self.queue(prompt + '\r\n')
                    elif self.line is not None and cmd in ('s', 'f', 'i', 'n'):
                        if cmd == 'n':
                            self.start_lane()
                        else:
                            self.active = (2,)
                            self.line['mode'] = {'s': 'CHECK', 'f': 'P',
                                                 'i': 'IMU_CHECK'}[cmd]
                            self.line['wheel_kp'] = self.kp
                            self.line['wheel_ki'] = self.ki
                            self.line['start_flag'][0] = True
                            self.queue('START line,{}\r\n'.format(self.line['mode']))
                    elif cmd in ('l', 'r', 'b'):
                        self.active = (0, 1) if cmd == 'b' else ((0,) if cmd == 'l' else (1,))
                        message = ''
                        for i in self.active:
                            self.requests[i].update(mode=self.mode, duty_pct=self.duty,
                                                    setpoint_rad_s=self.setpoint, kp=self.kp, ki=self.ki)
                            self.starts[i][0] = True
                            message += 'START {},{}\r\n'.format(('left', 'right')[i], self.mode)
                        self.queue(message)
                    else:
                        self.queue('ERROR unknown command\r\nREADY\r\n')
            yield self.state

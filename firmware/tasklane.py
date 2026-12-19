from array import array
from math import isfinite
from time import ticks_us, ticks_diff
import gc
from imu import wrap_angle
from taskgarage import GarageRoute
from lanestates import (
    CHECK, FOLLOW, DEPART, TURN_BACK, FOLLOW_NEW,
    GARAGE_ENTER, GARAGE_TURN, GARAGE_DRIVE, GARAGE_REVERSE, GARAGE_EXIT_TURN,
    EXIT_FOLLOW, CUP_TURN, CUP_FOLLOW, CUP_PUSH, CUP_BACK,
    CP3_TURN, CP3_FOLLOW, CP3_ALIGN, ROUTE_FOLLOW, STOP, STAGE_NAMES,
    WHITE, LINE, BAR, UNKNOWN, SURFACE_NAMES, BAR_CONFIRM_SAMPLES, LANE_HEADER,
)


# Persistent course-test start with the axle centered on CP3.
START_AT_CP3 = False

# Candidate stop-bar rule from measured track data: normal line ~0.83, finish bar ~7.82.
BAR_TOTAL_THRESHOLD = 5.0
CHECKPOINT_DEBOUNCE_US = 2000000
# Once the robot has moved halfway across the lanes, turn toward a
# position-dependent heading instead of continuing to turn back forever.
# Heading error -> requested yaw rate; both constants are deliberately gentle.
LATERAL_HEADING_GAIN = 2.5  # rad heading per metre of lateral error
HEADING_RATE_GAIN = 1.2     # yaw-rate request per rad heading error
MAX_TARGET_HEADING_RAD = 0.22
# Require some actual lateral travel before accepting a line. The sensor array
# detects a line before the robot centre reaches the nominal 0.200 m spacing.
TARGET_LINE_MIN_FRACTION = 0.50
POST_CP1_BASE_RAD_S = 2.6
POST_CP1_STEERING_GAIN = 1.70
POST_CP1_LINE_LOSS_MS = 250
CURVE_DELAY_S = 3.0
CURVE_CENTROID_MM = 8.0
GARAGE_BASE_RAD_S = 3.0
GARAGE_END_CONFIRM_MS = 300
CURVE_LINE_LOSS_MS = 500
GARAGE_CENTER_MM = 8.0
GARAGE_STRAIGHT_CONFIRM_US = 1000000
TURN_BOOST_CENTROID_MM = 6.0
# Keep a small heading toward the next lane until it is physically sensed.
# Otherwise lateral velocity tends to zero before the sensor finds the line.
SEARCH_MIN_HEADING_RAD = 0.12
SEARCH_MAX_LATERAL_M = 0.25  # hard cap on estimated travel (target 0.20 m)
SEARCH_TIMEOUT_S = 26.0      # includes departure + turn-back; overall run is 35 s

def classify(weights, black_levels, line_level, white_level):
    total = 0.0
    minimum, maximum, black = 1.0, 0.0, 0
    for i in range(13):
        w = weights[i]
        if not isfinite(w) or not 0 <= w <= 1:
            raise ValueError('Invalid calibrated line weight')
        total += w
        minimum, maximum = min(minimum, w), max(maximum, w)
        if w >= black_levels[i]:
            black += 1
    if black == 13 or total >= BAR_TOTAL_THRESHOLD:
        surface = BAR
    elif maximum <= white_level:
        surface = WHITE
    elif maximum >= line_level:
        surface = LINE
    else:
        surface = UNKNOWN
    return surface, total, minimum, maximum, black


class TaskLane(GarageRoute):
    MODES = ('P', 'CHECK', 'LANE')

    def __init__(self, sensor, imu, shared, data, exit_flag, config, calibration,
                 bumpers):
        super().__init__(sensor, shared, data, exit_flag, config, calibration)
        self.imu = imu
        if len(bumpers) != 6:
            raise ValueError('Need six bumper inputs')
        self.bumpers = bumpers
        zeros = [0.0] * self.capacity
        for key in ('yaw', 'rate', 'lateral', 'speed'):
            data[key] = array('f', zeros)
        del zeros
        for key in ('stage', 'surface', 'black_count'):
            data[key] = bytearray(self.capacity)
        gc.collect()
        self.stage, self.surface = CHECK, UNKNOWN
        self.heading = self.heading_start = self.yaw = self.rate = 0.0
        self.lateral = self.speed = self.rate_request = 0.0
        self.minw = self.maxw = self.black_count = 0
        self.departed = self.last_update = 0
        self.last_line_us = 0
        self.white_since = None
        self.cleared = False
        self.bar_streak = 0
        self.checkpoint_count = 0
        self.last_checkpoint_us = 0
        self.curve_seen = False
        self.garage_armed = False
        self.garage_centered_us = 0
        self.garage_distance = 0.0
        self.garage_last_us = 0
        self.garage_heading = 0.0
        self.bumper_low_us = 0
        self.bumper_low_index = -1
        self.route_checkpoint = 0
        self.route_bias_until = 0
        self.route_loop_started = 0
        # Reserve route attributes while parked so the instance dictionary
        # does not have to grow at the merge or during reverse.
        self.cp4_straight = self.cp4_saved_heading = self.cp4_entry_heading = None
        self.cp4_limit = self.cp4_deadline = self.cp4_narrow_count = 0
        self.cp4_prev = self.cp4_turn = 0.0
        self.cp7_tip_armed = False
        self.cp7_deadline = 0
        self.cp8_seen_m = self.cp8_edge_m = self.cp8_steer = 0.0
        self.cp8_x = self.cp8_y = self.cp8_ink_x = self.cp8_ink_y = 0.0
        self.cp8_anchor_d = self.cp8_exit_heading = 0.0
        self.cp8_tangent = self.cp8_curvature = 0.0

    def extended(self):
        return self.settings.get('mode') == 'LANE'

    def prepare(self):
        mode = self.shared['mode']
        self.LOG_RESERVE = 16 if mode == 'LANE' else 3
        overrides = None
        if mode == 'LANE':
            overrides = dict(base_rad_s=self.config['lane_base_rad_s'],
                             duration_s=self.config['lane_run_timeout_s'])
        super().prepare(overrides)
        if mode == 'LANE':
            # Allow time for a bounded search. The previous 18 s timeout
            # expired just as the robot approached the nominal 200 mm offset.
            self.settings['maneuver_timeout_s'] = SEARCH_TIMEOUT_S
        if not self.extended():
            return
        s = self.settings
        if (s['lane_direction'] not in (-1, 1)
                or not 0 < s['wheel_radius_m'] < 0.2
                or not 0 <= s['white_level'] < s['line_level'] < 1):
            raise ValueError('Lane settings out of range')
        levels = s['black_levels']
        if len(levels) != 13 or any(not isfinite(x) or not s['white_level'] < x < 1
                                  for x in levels):
            raise ValueError('Need 13 calibrated black thresholds')
        status = self.imu.calibration_status()
        if status[1] != 3 or status[2] != 3:
            raise RuntimeError('IMU calibration is not ready; run the IMU check')
        s['initial_gyro_cal'] = status[1]
        s['initial_accel_cal'] = status[2]
        s['line_hold_level'] = s['white_level']
        s['max_sensor_imu_us'] = 0
        s['final_lateral_m'] = 0.0
        s['departure_time_s'] = -1.0
        s['turn_back_time_s'] = -1.0
        s['target_time_s'] = -1.0
        self.stage = FOLLOW
        self.lateral = self.speed = self.yaw = self.rate = self.rate_request = 0.0
        self.last_line_us = 0
        self.white_since, self.cleared = None, False
        self.bar_streak = 0
        self.checkpoint_count = 0
        self.last_checkpoint_us = 0
        self.curve_seen = False
        self.garage_armed = False
        self.garage_centered_us = 0
        self.garage_distance = 0.0
        self.garage_last_us = 0
        self.garage_heading = 0.0
        self.bumper_low_us = 0
        self.bumper_low_index = -1
        self.route_checkpoint = 0
        self.route_bias_until = 0
        self.route_loop_started = 0
        s['garage_bumper_trigger'] = 'NONE'
        self.shared['garage_reverse_feedback'] = False
        for side in range(2):
            self.shared['velocity_valid'][side] = False
        gc.collect()
        self.prepared = ticks_us()

    def sample(self):
        if not self.extended():
            return super().sample()
        before = ticks_us()
        self.heading, measured_rate = self.imu.update()
        if not isfinite(self.heading) or not isfinite(measured_rate):
            raise ValueError('Invalid IMU reading')
        self.rate += 0.25 * (measured_rate - self.rate)
        raw = self.sensor.read_raw()
        weights = self.sensor.normalized(raw)
        s = self.settings
        level = s['line_level']
        if self.state == self.RUN and self.stage in (FOLLOW, FOLLOW_NEW):
            #keep tracking a detected line until it falls to the white level
            level = s['line_hold_level']
        elif (self.state == self.RUN and self.surface == LINE and
              (self.stage == EXIT_FOLLOW or
               (self.stage == ROUTE_FOLLOW and self.route_checkpoint == 7))):
            # Use the lower threshold only while the previous sample held the stripe.
            level = s['line_hold_level']
        self.surface, self.last_weight, self.minw, self.maxw, self.black_count = classify(
            weights, s['black_levels'], level, s['white_level'])
        self.sensor.total_weight = self.last_weight
        #classify all black and all white before computing a centroid
        centroid = None
        if self.surface == LINE:
            weighted = 0.0
            for i in range(13):
                weighted += weights[i] * self.sensor.positions[i]
            centroid = weighted / self.last_weight
            if not isfinite(centroid) or abs(centroid) > 24.001:
                raise ValueError('Invalid centroid')
        if self.stage in (DEPART, TURN_BACK) and self.surface == WHITE:
            self.filtered_centroid = None  # the next line needs a fresh centroid
        centroid = self.smooth_centroid(centroid)
        self.last_centroid = centroid
        elapsed = ticks_diff(ticks_us(), before)
        s['max_sensor_imu_us'] = max(s['max_sensor_imu_us'], elapsed)
        if elapsed > s['line_timeout_ms'] * 1000:
            raise RuntimeError('Sensor and IMU reads exceeded safety timeout')
        return centroid

    def change_stage(self, stage, elapsed):
        self.stage = stage
        self.force_log = True
        if stage == DEPART:
            self.settings['departure_time_s'] = elapsed / 1000000
        elif stage == TURN_BACK:
            self.settings['turn_back_time_s'] = elapsed / 1000000
        elif stage == FOLLOW_NEW:
            self.settings['target_time_s'] = elapsed / 1000000

    def steer(self, centroid):
        super().steer(centroid)
        if self.settings['mode'] == 'LANE':
            elapsed_s = ticks_diff(ticks_us(), self.started) / 1000000
            aligning = (self.stage == FOLLOW_NEW
                        and elapsed_s < self.settings['target_time_s'] + CURVE_DELAY_S)
            initial_curve = (self.stage == FOLLOW_NEW and not aligning
                             and centroid >= CURVE_CENTROID_MM)
            if initial_curve:
                self.curve_seen = True
            tight_turn = (initial_curve or (self.curve_seen
                          and abs(centroid) >= TURN_BOOST_CENTROID_MM))
            if aligning:
                # The next straight is parallel to the departure line. Slow down
                # while combining the new centroid with the IMU heading and rate.
                base = self.settings['base_rad_s'] / 2
                limit = min(base, self.settings['steering_limit_rad_s'])
                turn = self.settings['line_kp'] * centroid - 2.0 * self.yaw - 0.4 * self.rate
                turn = max(-limit, min(limit, turn))
                self.command_wheels(base - turn, base + turn)
            elif tight_turn:
                limit = self.settings['wheel_max_rad_s']
                left, right = self.shared['setpoints']
                correction = POST_CP1_STEERING_GAIN * (right - left) / 2
                self.shared['setpoints'][0] = max(
                    0.0, min(limit, POST_CP1_BASE_RAD_S - correction))
                self.shared['setpoints'][1] = max(
                    0.0, min(limit, POST_CP1_BASE_RAD_S + correction))
            elif self.checkpoint_count >= 1:
                left, right = self.shared['setpoints']
                correction = (right - left) / 2
                self.shared['setpoints'][0] = max(0.0, GARAGE_BASE_RAD_S - correction)
                self.shared['setpoints'][1] = min(
                    self.settings['wheel_max_rad_s'], GARAGE_BASE_RAD_S + correction)
            self.shared['active'] = True
        self.rate_request = 0.0

    def steer_rate(self, requested):
        s = self.settings
        self.rate_request = requested
        correction = 2.0 * requested + s['yaw_kp'] * (requested - self.rate)
        #symmetric saturation preserves the average forward request
        limit = min(s['steering_limit_rad_s'], s['base_rad_s'],
                    s['wheel_max_rad_s'] - s['base_rad_s'])
        correction = max(-limit, min(limit, correction))
        self.shared['setpoints'][0] = s['base_rad_s'] - correction
        self.shared['setpoints'][1] = s['base_rad_s'] + correction
        self.shared['stamp_us'] = ticks_us()
        self.shared['active'] = True

    def wheel_speed(self, now):
        for side in range(2):
            if (not self.shared['velocity_valid'][side]
                    or ticks_diff(now, self.shared['velocity_stamp_us'][side])
                    > self.settings['encoder_timeout_ms'] * 1000):
                raise RuntimeError('Encoder velocity is stale')
            if not isfinite(self.shared['wheel_velocity'][side]):
                raise ValueError('Invalid wheel velocity')
        return self.settings['wheel_radius_m'] * (
            self.shared['wheel_velocity'][0] + self.shared['wheel_velocity'][1]) / 2

    def line_present(self, now, error):
        if self.surface == LINE:
            self.last_line_us = now
            # The printed CP2 marker is not consistently wide/dark enough to
            # classify as BAR.  The route itself is reliable: after the first
            # major curve, a sustained centered straight confirms that CP2 has
            # been passed and that the next true line end is the garage entry.
            if self.curve_seen:
                if abs(self.last_centroid) <= GARAGE_CENTER_MM:
                    if self.garage_centered_us == 0:
                        self.garage_centered_us = now
                    elif ticks_diff(now, self.garage_centered_us) >= GARAGE_STRAIGHT_CONFIRM_US:
                        self.garage_armed = True
                        if self.checkpoint_count == 0:
                            self.checkpoint_count = 1
                            self.last_checkpoint_us = now
                elif not self.garage_armed:
                    self.garage_centered_us = 0
            return True
        loss_ms = self.settings['line_loss_ms']
        if self.curve_seen:
            loss_ms = POST_CP1_LINE_LOSS_MS
        if self.garage_armed:
            loss_ms = GARAGE_END_CONFIRM_MS
        if (self.surface == BAR or ticks_diff(now, self.last_line_us)
                >= loss_ms * 1000):
            if self.garage_armed and self.surface != BAR:
                self.start_garage(now)
            else:
                self.finish('NO_LINE', error)
        else:
            #keep the last steering request through a brief detection gap
            self.shared['stamp_us'] = now
        return False

    def start(self, centroid):
        if not self.extended():
            return super().start(centroid)
        self.heading_start = self.heading
        self.yaw = 0.0
        self.last_update = self.started
        self.last_line_us = self.started
        if START_AT_CP3:
            self.stage = CP3_ALIGN
            self.garage_distance = None  # axle is already on the checkpoint
            self.garage_last_us = self.started
            self.shared['garage_reverse_feedback'] = 'zero_pwm'
            self.garage_motion(self.started)
        else:
            self.command_wheels(1.0, 1.0)

    def control(self, centroid, elapsed):
        if not self.extended():
            return super().control(centroid, elapsed)
        s = self.settings
        now = ticks_us()
        self.yaw = wrap_angle(self.heading - self.heading_start)
        if elapsed >= s['duration_s'] * 1000000:
            self.finish('TIMEOUT', 'Run ended before the target stop bar')
            return
        self.speed = self.wheel_speed(now)

        if self.stage in (GARAGE_ENTER, GARAGE_TURN, GARAGE_DRIVE,
                          GARAGE_REVERSE, GARAGE_EXIT_TURN, EXIT_FOLLOW,
                          CUP_TURN, CUP_FOLLOW, CUP_PUSH, CUP_BACK,
                          CP3_TURN, CP3_FOLLOW, CP3_ALIGN):
            self.garage_motion(now)
            return

        if self.stage == ROUTE_FOLLOW:
            self.route_motion(now)
            return

        if self.stage == FOLLOW:
            # Start gently, then give normal line following its full departure interval.
            if elapsed < 1000000:
                self.last_line_us = now
                self.command_wheels(1.0, 1.0)
                return
            if not self.line_present(now, 'Starting line lost before departure'):
                return
            if elapsed - 1000000 >= s['departure_s'] * 1000000:
                self.heading_start = self.heading
                self.yaw = self.lateral = 0.0
                self.departed = self.last_update = now
                self.change_stage(DEPART, elapsed)
                self.steer_rate(s['lane_direction'] * s['lane_rate_rad_s'])
            else:
                self.steer(centroid)
            return

        if self.stage in (DEPART, TURN_BACK):
            if ticks_diff(now, self.departed) >= s['maneuver_timeout_s'] * 1000000:
                self.finish('TARGET_TIMEOUT', 'Neighboring line was not acquired')
                return
            if abs(self.yaw) > s['max_yaw_rad']:
                self.finish('YAW_LIMIT', 'Heading exceeded the maneuver limit')
                return
            dt_us = ticks_diff(now, self.last_update)
            self.last_update = now
            if not 0 < dt_us <= s['max_update_ms'] * 1000:
                raise RuntimeError('Lane update timing is invalid')
            self.lateral += self.speed * self.yaw * (dt_us / 1000000)
            if not isfinite(self.lateral):
                raise ValueError('Invalid displacement estimate')
            if self.surface == WHITE:
                if self.white_since is None:
                    self.white_since = now
                if ticks_diff(now, self.white_since) >= s['clear_ms'] * 1000:
                    self.cleared = True
            else:
                self.white_since = None
            if self.surface == BAR:
                self.finish('UNEXPECTED_BAR', 'Stop bar reached before target-line acquisition')
                return
            if self.stage == DEPART and s['lane_direction'] * self.lateral >= s['lane_spacing_m'] / 2:
                self.change_stage(TURN_BACK, elapsed)
            signed_lateral = s['lane_direction'] * self.lateral
            if (self.stage == TURN_BACK and signed_lateral >= SEARCH_MAX_LATERAL_M):
                self.finish('TARGET_NOT_FOUND',
                            'Search ended at lateral travel safety limit')
                return
            # The target line can enter the 48 mm sensor array before the robot
            # centre is exactly 200 mm across. Ignore anything detected too early
            # (such as the departure line), but accept a legitimate nearby line.
            near_target = signed_lateral >= (s['lane_spacing_m']
                                              * TARGET_LINE_MIN_FRACTION)
            if (self.stage == TURN_BACK and self.cleared and near_target
                    and self.surface == LINE):
                self.change_stage(FOLLOW_NEW, elapsed)
                self.last_line_us = now
                self.steer(centroid)
            elif self.stage == DEPART:
                self.steer_rate(s['lane_direction'] * s['lane_rate_rad_s'])
            else:
                # Steering by displacement and heading avoids overshooting
                # the original heading. Keep a modest heading toward the
                # neighbouring lane until line acquisition or safety stop.
                remaining = s['lane_spacing_m'] - signed_lateral
                desired = LATERAL_HEADING_GAIN * remaining
                # While still on WHITE, never let the desired heading fall
                # to zero. At 0.191 m with only ~0.02 rad heading, the last
                # attempt effectively stopped moving sideways. Maintain a
                # small positive heading until a line is found or the bounded
                # 0.25 m search limit is reached.
                if desired < SEARCH_MIN_HEADING_RAD:
                    desired = SEARCH_MIN_HEADING_RAD
                elif desired > MAX_TARGET_HEADING_RAD:
                    desired = MAX_TARGET_HEADING_RAD
                signed_yaw = s['lane_direction'] * self.yaw
                requested = HEADING_RATE_GAIN * (desired - signed_yaw)
                if requested > s['lane_rate_rad_s']:
                    requested = s['lane_rate_rad_s']
                elif requested < -s['lane_rate_rad_s']:
                    requested = -s['lane_rate_rad_s']
                self.steer_rate(s['lane_direction'] * requested)
            return

        if self.stage == FOLLOW_NEW:
            if self.surface == BAR:
                self.bar_streak += 1
                self.last_line_us = now
                if self.bar_streak == BAR_CONFIRM_SAMPLES and self.curve_seen:
                    separated = (self.checkpoint_count == 0 or ticks_diff(
                        now, self.last_checkpoint_us) >= CHECKPOINT_DEBOUNCE_US)
                    if separated:
                        self.checkpoint_count += 1
                        self.last_checkpoint_us = now
                # Keep the last motor command while crossing a checkpoint;
                # centroid is undefined while all sensors see black.
                if self.state == self.RUN:
                    self.shared['stamp_us'] = now
            else:
                self.bar_streak = 0
                if self.line_present(now, 'Target line lost after acquisition'):
                    self.steer(centroid)

    def record(self, elapsed_us):
        n = self.data['count']
        # Keep a final stop row when following beyond v20's last checkpoint.
        if n >= self.capacity - 1 and self.stage in (CP3_FOLLOW, CP3_ALIGN, ROUTE_FOLLOW):
            return
        super().record(elapsed_us)
        if self.extended():
            self.data['yaw'][n] = self.yaw
            self.data['rate'][n] = self.rate
            self.data['lateral'][n] = self.lateral
            self.data['speed'][n] = self.speed
            stage = self.stage
            if stage == ROUTE_FOLLOW and self.route_checkpoint >= 7:
                stage = STOP + self.route_checkpoint - 6
            self.data['stage'][n] = stage
            self.data['surface'][n] = self.surface
            self.data['black_count'][n] = self.black_count

    def finish(self, status, error=''):
        if self.extended():
            self.shared['garage_reverse_feedback'] = False
            self.stage = STOP
            self.rate_request = 0.0
            self.settings['final_lateral_m'] = self.lateral
        super().finish(status, error)

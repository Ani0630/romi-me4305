# Compile the garage and cup stages separately on memory-limited boards.
from math import pi
from time import ticks_us, ticks_diff
from imu import wrap_angle
from taskroute import RouteFinish
from lanestates import (
    GARAGE_ENTER, GARAGE_TURN, GARAGE_DRIVE, GARAGE_REVERSE, GARAGE_EXIT_TURN,
    EXIT_FOLLOW, CUP_TURN, CUP_FOLLOW, CUP_PUSH, CUP_BACK,
    CP3_TURN, CP3_FOLLOW, CP3_ALIGN, WHITE, LINE, BAR, BAR_CONFIRM_SAMPLES,
)


GARAGE_WIDTH_M = 0.150
GARAGE_ENTRY_M = GARAGE_WIDTH_M / 2
GARAGE_ENTRY_RAD_S = 1.8
GARAGE_ALIGN_RAD_S = 1.2
GARAGE_ALIGN_TOLERANCE_RAD = 0.05
GARAGE_TURN_RAD_S = 2.0
GARAGE_TURN_SLOW_RAD_S = 0.8
GARAGE_TURN_SLOW_ANGLE_RAD = 0.30
GARAGE_TURN_ANGLE_RAD = 1.57
GARAGE_WALL_RAD_S = 1.8
GARAGE_HEADING_KP = 2.5
GARAGE_HEADING_RATE_KD = 0.6
GARAGE_HEADING_CORRECTION_MAX = 0.7
BUMPER_CONFIRM_US = 60000
GARAGE_REVERSE_RAD_S = 0.8
GARAGE_REVERSE_CORRECTION_MAX = 0.12
# The drawn exit stripe is about 0.11 m from the inside face of the wall.
GARAGE_REVERSE_MAX_M = 0.15
GARAGE_REVERSE_TIMEOUT_US = 6000000
GARAGE_STOP_TIMEOUT_US = 500000
GARAGE_STOP_RAD_S = 0.35
EXIT_TURN_RAD_S = 1.6
# Do not drive forward while still facing diagonally across the exit line.
# The old 0.60 rad handoff intermittently crossed the line before recovery.
EXIT_LINE_HANDOFF_RAD = 0.30
# The garage exit is narrow and starts with a large centroid error.  The v20
# value was physically verified; faster motion crossed the line before the
# heading loop could square the Romi with it.
EXIT_LINE_RAD_S = 1.2
EXIT_LINE_KP = 0.015
EXIT_STEERING_MAX = 0.50
EXIT_LINE_LOSS_MS = 1200
CUP_AIM_RAD = pi / 180  # 1 degree counterclockwise, through the push only
CUP_LINE_RAD_S = 2.0
CUP_PUSH_RAD_S = 1.2
CUP_APPROACH_MAX_M = 0.145
CUP_LINE_LOSS_MS = 300
CUP_BACK_RAD_S = 1.0
CUP_BACK_MAX_M = 0.55
CP3_LINE_RAD_S = 2.4


class GarageRoute(RouteFinish):
    def command_wheels(self, left, right):
        self.shared['setpoints'][0] = left
        self.shared['setpoints'][1] = right
        self.shared['stamp_us'] = ticks_us()
        self.shared['active'] = True

    def command_heading(self, base):
        error = wrap_angle(self.garage_heading - self.heading)
        correction = GARAGE_HEADING_KP * error - GARAGE_HEADING_RATE_KD * self.rate
        limit = (GARAGE_REVERSE_CORRECTION_MAX if base < 0
                 else GARAGE_HEADING_CORRECTION_MAX)
        correction = max(-limit, min(limit, correction))
        self.command_wheels(base - correction, base + correction)

    def command_line(self, centroid, base):
        limit = self.settings['steering_limit_rad_s']
        correction = max(-limit, min(limit, self.settings['line_kp'] * centroid))
        self.command_wheels(max(0.0, base - correction),
                            min(self.settings['wheel_max_rad_s'], base + correction))

    def command_exit_line(self, centroid):
        heading_error = wrap_angle(self.garage_heading - self.heading)
        correction = (EXIT_LINE_KP * centroid
                      + GARAGE_HEADING_KP * heading_error
                      - GARAGE_HEADING_RATE_KD * self.rate)
        correction = max(-EXIT_STEERING_MAX,
                         min(EXIT_STEERING_MAX, correction))
        self.command_wheels(EXIT_LINE_RAD_S - correction,
                            EXIT_LINE_RAD_S + correction)

    def pivot_heading(self, speed, in_place=False):
        error = wrap_angle(self.garage_heading - self.heading)
        if abs(error) <= GARAGE_ALIGN_TOLERANCE_RAD:
            self.command_wheels(0.0, 0.0)
            return abs(self.rate) <= 0.25
        if error * self.rate > 0 and abs(self.rate) > 0.25:
            self.command_wheels(0.0, 0.0)
            return False
        turn_speed = GARAGE_TURN_SLOW_RAD_S if abs(error) <= 0.30 else speed
        inner = -turn_speed if in_place else 0.0
        if error < 0:
            self.command_wheels(turn_speed, inner)
        else:
            self.command_wheels(inner, turn_speed)
        return False

    def bumper_index(self):
        for index, pin in enumerate(self.bumpers):
            if pin.value() == 0:
                return index
        return -1

    def start_garage(self, now):
        self.stage = GARAGE_ENTER
        self.force_log = True
        # The final curve can end before the Romi is square with the garage.
        # Align to 90 degrees from the original route before crossing the
        # entrance; a negative distance marks this alignment sub-stage.
        self.garage_heading = wrap_angle(
            self.heading_start + self.settings['lane_direction'] * pi / 2)
        self.garage_distance = -1.0
        self.garage_last_us = now
        self.bumper_low_us = 0
        self.bumper_low_index = -1
        self.command_wheels(0.0, 0.0)

    def garage_motion(self, now):
        if self.stage == GARAGE_ENTER:
            heading_error = wrap_angle(self.garage_heading - self.heading)
            if self.garage_distance < 0:
                if abs(heading_error) <= GARAGE_ALIGN_TOLERANCE_RAD:
                    self.garage_distance = 0.0
                    self.garage_last_us = now
                    self.command_wheels(GARAGE_ENTRY_RAD_S, GARAGE_ENTRY_RAD_S)
                elif heading_error < 0:
                    self.command_wheels(GARAGE_ALIGN_RAD_S, 0.0)
                else:
                    self.command_wheels(0.0, GARAGE_ALIGN_RAD_S)
                return
            dt_us = ticks_diff(now, self.garage_last_us)
            self.garage_last_us = now
            if not 0 < dt_us <= self.settings['max_update_ms'] * 1000:
                raise RuntimeError('Garage entry timing is invalid')
            self.garage_distance += max(0.0, self.speed) * dt_us / 1000000
            if self.garage_distance >= GARAGE_ENTRY_M:
                self.stage = GARAGE_TURN
                self.force_log = True
                # The entry may already be a few degrees into the right turn.
                # Use the same wall target for the pivot and straight drive.
                self.garage_heading = wrap_angle(self.garage_heading - GARAGE_TURN_ANGLE_RAD)
                self.command_wheels(GARAGE_TURN_RAD_S, 0.0)
            else:
                self.command_heading(GARAGE_ENTRY_RAD_S)
            return
        if self.stage == GARAGE_TURN:
            remaining = wrap_angle(self.heading - self.garage_heading)
            if remaining <= 0:
                self.stage = GARAGE_DRIVE
                self.force_log = True
                self.bumper_low_us = 0
                self.bumper_low_index = -1
                self.command_wheels(GARAGE_WALL_RAD_S, GARAGE_WALL_RAD_S)
            else:
                turn_speed = (GARAGE_TURN_SLOW_RAD_S
                              if remaining <= GARAGE_TURN_SLOW_ANGLE_RAD
                              else GARAGE_TURN_RAD_S)
                self.command_wheels(turn_speed, 0.0)
            return
        if self.stage == GARAGE_DRIVE:
            index = self.bumper_index()
            if index < 0:
                self.bumper_low_us = 0
                self.bumper_low_index = -1
            elif index != self.bumper_low_index:
                self.bumper_low_us = now
                self.bumper_low_index = index
            elif ticks_diff(now, self.bumper_low_us) >= BUMPER_CONFIRM_US:
                names = ('PB12', 'PB11', 'PB2', 'PB15', 'PB14', 'PB13')
                self.settings['garage_bumper_trigger'] = names[index]
                self.stage = GARAGE_REVERSE
                self.force_log = True
                self.garage_distance = 0.0
                self.garage_last_us = self.garage_reverse_started_us = now
                self.garage_line_candidate = False
                self.shared['garage_reverse_feedback'] = True
                self.command_heading(-GARAGE_REVERSE_RAD_S)
                return
            self.command_heading(GARAGE_WALL_RAD_S)
            return

        if self.stage == GARAGE_REVERSE:
            dt_us = ticks_diff(now, self.garage_last_us)
            self.garage_last_us = now
            if not 0 < dt_us <= self.settings['max_update_ms'] * 1000:
                raise RuntimeError('Garage reverse timing is invalid')
            self.garage_distance += max(0.0, -self.speed) * dt_us / 1000000
            # The stripe starts near the edge of the array's path. Brake on
            # the first line sample and accept a strong hit immediately.
            # For a weaker hit, confirm that the next sample is still off white.
            exit_line = self.surface in (LINE, BAR)
            if (self.surface == BAR or self.black_count > 0
                    or (self.garage_line_candidate and self.surface != WHITE)):
                self.stage = GARAGE_EXIT_TURN
                self.bar_streak = 0
                self.force_log = True
                self.garage_heading = wrap_angle(
                    self.heading_start + self.settings['lane_direction'] * pi / 2)
                self.command_wheels(0.0, 0.0)
            elif self.garage_distance >= GARAGE_REVERSE_MAX_M:
                self.finish('EXIT_LINE_NOT_FOUND',
                            'Garage reverse reached its travel limit')
            elif ticks_diff(now, self.garage_reverse_started_us) >= GARAGE_REVERSE_TIMEOUT_US:
                self.finish('EXIT_LINE_NOT_FOUND', 'Garage reverse timed out')
            elif exit_line:
                self.garage_line_candidate = True
                self.command_wheels(0.0, 0.0)
            else:
                self.garage_line_candidate = False
                self.command_heading(-GARAGE_REVERSE_RAD_S)
            return

        if self.stage == GARAGE_EXIT_TURN:
            if self.shared['garage_reverse_feedback']:
                left, right = self.shared['wheel_velocity']
                if max(abs(left), abs(right)) > GARAGE_STOP_RAD_S:
                    elapsed = ticks_diff(now, self.garage_last_us)
                    self.command_wheels(0.0, 0.0)
                    if elapsed >= 2 * GARAGE_STOP_TIMEOUT_US:
                        self.finish('EXIT_BRAKE_TIMEOUT', 'Garage reverse did not settle')
                    elif elapsed >= GARAGE_STOP_TIMEOUT_US:
                        # Give rocking wheels time to settle without counter-torque.
                        self.shared['garage_reverse_feedback'] = 'zero_pwm'
                    return
                self.shared['garage_reverse_feedback'] = False
            # An oblique crossing can put the stripe under the array briefly.
            # Keep the geometric target while checking that the line holds.
            if (self.surface == LINE and abs(self.last_centroid) <= 20.0
                    and abs(wrap_angle(self.garage_heading - self.heading)) <= EXIT_LINE_HANDOFF_RAD):
                self.command_wheels(0.0, 0.0)
                self.bar_streak = self.bar_streak + 1 if abs(self.rate) <= 0.25 else 0
                if self.bar_streak < BAR_CONFIRM_SAMPLES:
                    return
            else:
                self.bar_streak = 0
                if not self.pivot_heading(EXIT_TURN_RAD_S):
                    return
            self.stage = EXIT_FOLLOW
            self.force_log = True
            self.cleared = self.surface == LINE
            self.bar_streak = 0
            self.last_line_us = now
            if self.cleared:
                self.command_exit_line(self.last_centroid)
            else:
                self.command_heading(EXIT_LINE_RAD_S)
            return

        if self.stage == EXIT_FOLLOW:
            if self.last_line_us is None:  # only during a missed-pickup retry
                self.retry_exit(now)
                return
            if self.surface == LINE:
                self.cleared = True
                self.bar_streak = 0
                self.last_line_us = now
                self.command_exit_line(self.last_centroid)
            elif self.surface == BAR and self.cleared:
                self.bar_streak += 1
                self.last_line_us = now
                if self.bar_streak >= BAR_CONFIRM_SAMPLES:
                    self.stage = CUP_TURN
                    self.force_log = True
                    self.garage_heading = wrap_angle(self.heading_start + CUP_AIM_RAD)
                    self.command_wheels(0.0, 0.0)
                else:
                    self.command_heading(EXIT_LINE_RAD_S)
            elif ticks_diff(now, self.last_line_us) >= EXIT_LINE_LOSS_MS * 1000:
                # Only retry a missed pickup, never a later loss. On white,
                # filtered_centroid still holds the last stripe seen in the turn.
                last = self.filtered_centroid
                if (not self.cleared and self.surface == WHITE
                        and last is not None and abs(last) >= 8.0):
                    self.last_line_us = None
                    self.exit_retry = 1 if last > 0 else -1
                    self.garage_last_us = now
                    self.filtered_centroid = None
                    self.bar_streak = 0
                    self.shared['garage_reverse_feedback'] = 'zero_pwm'
                    self.command_wheels(0.0, 0.0)
                    self.force_log = True
                else:
                    self.finish('EXIT_LINE_LOST', 'Garage exit line was lost')
            else:
                self.bar_streak = 0
                self.command_heading(EXIT_LINE_RAD_S)
            return

        if self.stage == CUP_TURN:
            if self.shared['garage_reverse_feedback'] != 'zero_pwm':
                if self.pivot_heading(EXIT_TURN_RAD_S):
                    # Leave the stop command in place across motor updates.
                    # Zero PWM clears both PI histories and both speed ramps.
                    self.shared['garage_reverse_feedback'] = 'zero_pwm'
                    self.garage_last_us = now
                return
            self.command_wheels(0.0, 0.0)
            elapsed = ticks_diff(now, self.garage_last_us)
            if elapsed >= 1000000:
                self.finish('CUP_SETTLE_TIMEOUT')
                return
            left, right = self.shared['wheel_velocity']
            if (elapsed < 160000 or abs(self.rate) > 0.12
                    or max(abs(left), abs(right)) > GARAGE_STOP_RAD_S):
                return
            # Enable immediate braking on a zero wheel target during approach.
            self.shared['garage_reverse_feedback'] = True
            self.stage = CUP_FOLLOW
            self.force_log = True
            self.cleared = False
            self.last_line_us = self.garage_last_us = now
            self.command_heading(CUP_LINE_RAD_S)
            return

        if self.stage == CUP_FOLLOW:
            # Measure drift from the adjusted cup heading. Keep the stripe for push timing.
            error = wrap_angle(self.heading - self.garage_heading)
            if self.surface == LINE:
                self.cleared = True
                self.last_line_us = now
            elif self.surface == BAR:
                self.last_line_us = now
            if (ticks_diff(now, self.garage_last_us) >= 2500000 or
                    (self.cleared and ticks_diff(now, self.last_line_us)
                     >= CUP_LINE_LOSS_MS * 1000)):
                self.shared['garage_reverse_feedback'] = False
                # Pushing needs both encoders for distance and a straight entry.
                if min(self.shared['wheel_velocity']) < 0.15:
                    self.finish('CUP_WHEEL_SLOW')
                    return
                if abs(error) > 0.14:
                    self.finish('CUP_HEADING_LOST')
                    return
                self.stage = CUP_PUSH
                self.force_log = True
                self.garage_distance = 0.0
                self.garage_last_us = now
                self.cleared = False
                self.command_heading(CUP_PUSH_RAD_S)
                return
            # Anticipate 0.12 s of rotation. Brake the leading wheel alone
            # if the projected heading misses the forward axis by about 5 deg.
            drift = error + 0.12 * self.rate
            if drift < -0.085:
                self.command_wheels(0.0, EXIT_TURN_RAD_S)
            elif drift > 0.085:
                self.command_wheels(EXIT_TURN_RAD_S, 0.0)
            else:
                self.command_heading(CUP_LINE_RAD_S)
            return

        if self.stage in (CUP_PUSH, CUP_BACK):
            dt_us = ticks_diff(now, self.garage_last_us)
            self.garage_last_us = now
            if not 0 < dt_us <= self.settings['max_update_ms'] * 1000:
                raise RuntimeError('Cup route timing is invalid')
            velocity = self.speed if self.stage == CUP_PUSH else -self.speed
            self.garage_distance += max(0.0, velocity) * dt_us / 1000000
            if self.stage == CUP_PUSH:
                if self.garage_distance < CUP_APPROACH_MAX_M:
                    self.command_heading(CUP_PUSH_RAD_S)
                    return
                self.stage = CUP_BACK
                self.force_log = True
                self.garage_distance = 0.0
                self.garage_last_us = now
                self.cleared = False
                self.bar_streak = 0
            elif self.surface == LINE:
                self.cleared = True
                self.bar_streak = 0
            elif self.surface == BAR and self.cleared:
                self.bar_streak += 1
            else:
                self.bar_streak = 0
            if self.bar_streak >= BAR_CONFIRM_SAMPLES:
                self.stage = CP3_TURN
                self.force_log = True
                self.garage_heading = wrap_angle(
                    self.heading_start + self.settings['lane_direction'] * pi / 2)
                self.command_wheels(0.0, 0.0)
            elif self.garage_distance >= CUP_BACK_MAX_M:
                self.finish('CROSS_NOT_FOUND', 'Cup-route cross was not detected')
            else:
                self.command_wheels(-CUP_BACK_RAD_S, -CUP_BACK_RAD_S)
            return

        if self.stage == CP3_TURN:
            if self.pivot_heading(EXIT_TURN_RAD_S):
                self.stage = CP3_FOLLOW
                self.force_log = True
                self.cleared = False
                self.bar_streak = 0
                self.last_line_us = now
                self.command_heading(CP3_LINE_RAD_S)
            return

        if self.stage == CP3_FOLLOW:
            if self.surface == LINE:
                self.cleared = True
                self.bar_streak = 0
                self.last_line_us = now
                self.command_line(self.last_centroid, CP3_LINE_RAD_S)
            elif self.surface == BAR:
                if self.cleared:
                    self.bar_streak += 1
                if self.bar_streak >= BAR_CONFIRM_SAMPLES:
                    self.stage = CP3_ALIGN
                    self.force_log = True
                    self.garage_distance = 0.0
                    self.garage_last_us = now
                    self.command_wheels(0.0, 0.0)
                else:
                    self.command_wheels(CP3_LINE_RAD_S, CP3_LINE_RAD_S)
            elif ticks_diff(now, self.last_line_us) >= 1000000:
                # At the end of the short branch the axle is already at the turn.
                self.stage = CP3_ALIGN
                self.force_log = True
                self.cleared = False
                self.garage_distance = None
                self.garage_last_us = now
                self.shared['garage_reverse_feedback'] = 'zero_pwm'
                self.command_wheels(0.0, 0.0)
            else:
                self.command_heading(CP3_LINE_RAD_S)
            return

        if self.stage == CP3_ALIGN:
            # The row has confirmed CP3. Advance its 85 mm lead to put the axle over the mark.
            if self.garage_distance is not None:
                dt_us = ticks_diff(now, self.garage_last_us)
                self.garage_last_us = now
                if not 0 < dt_us <= self.settings['max_update_ms'] * 1000:
                    raise RuntimeError('CP3 timing is invalid')
                self.garage_distance += self.speed * dt_us / 1000000
                if self.garage_distance < 0.085:
                    self.command_heading(CP3_LINE_RAD_S)
                    return
                self.garage_distance = None
                self.shared['garage_reverse_feedback'] = 'zero_pwm'
                self.command_wheels(0.0, 0.0)
                return
            if self.shared['garage_reverse_feedback'] == 'zero_pwm':
                left, right = self.shared['wheel_velocity']
                if max(abs(left), abs(right)) > GARAGE_STOP_RAD_S:
                    self.command_wheels(0.0, 0.0)
                    return
                self.garage_heading = wrap_angle(self.heading - pi / 2)
                self.shared['garage_reverse_feedback'] = True
                if not self.cleared:
                    self.filtered_centroid = None
                    self.bar_streak = 0
                    self.command_wheels(EXIT_TURN_RAD_S, -EXIT_TURN_RAD_S)
                    return
            if not self.cleared:
                # The outer sensors can see the outgoing stripe well before 90 deg.
                remaining = wrap_angle(self.heading - self.garage_heading)
                if remaining <= -pi / 4 or ticks_diff(now, self.garage_last_us) >= 6000000:
                    self.finish('CP3_LINE_LOST', 'No line in CP3 right turn')
                    return
                if self.surface != LINE or remaining > 0.05:  # at least 87 degrees
                    self.bar_streak = 0
                    self.command_wheels(EXIT_TURN_RAD_S, -EXIT_TURN_RAD_S)
                    return
                self.bar_streak += 1
                if self.bar_streak < 2 or abs(self.rate) > 0.20:
                    self.command_wheels(0.0, 0.0)
                    return
                self.filtered_centroid = None
            elif not self.pivot_heading(EXIT_TURN_RAD_S, in_place=True):
                return
            self.shared['garage_reverse_feedback'] = False
            self.start_route(now)

    def retry_exit(self, now):
        # Single slow pivot toward the last known side. Keep the original
        # exit heading as the reference and stay within its handoff window.
        elapsed = ticks_diff(now, self.garage_last_us)
        if (elapsed >= 2200000 or self.surface == BAR or
                abs(wrap_angle(self.heading - self.garage_heading)) >= EXIT_LINE_HANDOFF_RAD):
            self.finish('EXIT_LINE_LOST', 'Garage exit line was lost')
            return
        if self.shared['garage_reverse_feedback'] == 'zero_pwm':
            left, right = self.shared['wheel_velocity']
            if elapsed < 160000 or max(abs(left), abs(right)) > GARAGE_STOP_RAD_S:
                self.command_wheels(0.0, 0.0)
                return
            self.shared['garage_reverse_feedback'] = True
        if self.surface == LINE:
            self.command_wheels(0.0, 0.0)
            self.bar_streak += 1
            if self.bar_streak >= BAR_CONFIRM_SAMPLES and abs(self.rate) <= 0.20:
                self.shared['garage_reverse_feedback'] = False
                self.exit_retry = 0
                self.cleared = True
                self.bar_streak = 0
                self.last_line_us = now
                self.command_exit_line(self.last_centroid)
            return
        self.bar_streak = 0
        if self.exit_retry < 0:
            self.command_wheels(GARAGE_TURN_SLOW_RAD_S, 0.0)
        else:
            self.command_wheels(0.0, GARAGE_TURN_SLOW_RAD_S)

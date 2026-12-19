# CP4 loop, CP5 straight, slalom, CP6, and CP7 are kept in a separate
# module so the Nucleo never has to compile one oversized route source file.
from math import pi
from imu import wrap_angle
from time import ticks_diff, ticks_add
from taskline import TaskLine
from cp8finish import brake_at_tip, back_to_finish
from lanestates import ROUTE_FOLLOW, WHITE, LINE, BAR, BAR_CONFIRM_SAMPLES


ROUTE_BASE_RAD_S = 2.8
ROUTE_CURVE_RAD_S = 2.3
SLALOM_SPEED_SCALE = 0.5
CP7_MERGE_MIN_M = 1.35  # measured from pickup after the loop gap
ROUTE_LINE_KP = 0.065
ROUTE_STEERING_MAX = 1.45
ROUTE_LINE_LOSS_US = 900000
CP4_MERGE = 2
CP4_PICKUP = 3
CP4_EXIT_TOL_RAD = 0.08
CP4_GAP = 4


class RouteFinish(TaskLine):
    def start_route(self, now):
        self.stage = ROUTE_FOLLOW
        self.force_log = True
        self.cleared = False
        self.bar_streak = 0
        self.route_checkpoint = 0
        self.route_bias_until = 0
        self.garage_distance = 0.0
        self.garage_last_us = now
        self.cp4_straight = None
        self.last_line_us = now
        self.command_heading(ROUTE_BASE_RAD_S)

    def cp4_entry(self, now):
        dt = ticks_diff(now, self.garage_last_us)
        self.garage_last_us = now
        self.garage_distance += max(0.0, self.speed) * dt / 1000000
        if self.garage_distance < 0.16:
            return False  # first settle onto the stripe from CP3

        narrow = False
        if self.surface == LINE:
            first = -1
            count = 0
            level = self.settings['line_level']
            for i, weight in enumerate(self.sensor.weights):
                if weight >= level:
                    if first < 0:
                        first = i
                    last = i
                    count += 1
            # One contiguous group spanning at most 16 mm between sensor centers.
            narrow = 0 < count <= 5 and last - first + 1 == count

        if self.route_checkpoint == 0:
            if narrow:
                if abs(self.last_centroid) <= 6.0 and abs(self.rate) <= 0.35:
                    self.cp4_straight = self.heading
                return False
            if not self.cleared or self.surface not in (BAR, LINE):
                return False
            self.cp4_saved_heading = self.garage_heading
            self.garage_heading = self.heading if self.cp4_straight is None else self.cp4_straight
            self.route_checkpoint = CP4_MERGE
            self.cp4_limit = self.garage_distance + 0.10
            self.cp4_deadline = ticks_add(now, 1500000)
            self.bar_streak = self.cp4_narrow_count = 0
            self.force_log = True

        if self.garage_distance >= self.cp4_limit or ticks_diff(now, self.cp4_deadline) >= 0:
            self.finish('CP4_ENTRY_MISSED')
            return True

        if self.route_checkpoint == CP4_MERGE:
            self.bar_streak = self.bar_streak + 1 if self.surface == BAR else 0
            if self.bar_streak == BAR_CONFIRM_SAMPLES:
                self.route_checkpoint = CP4_PICKUP
                self.cp4_entry_heading = self.cp4_prev = self.heading
                self.cp4_turn = 0.0
                self.cp4_limit = min(self.cp4_limit, self.garage_distance + 0.06)
                self.force_log = True

        if narrow:
            self.cp4_narrow_count += 1
            if self.cp4_narrow_count >= 2:
                # Without a confirmed marker this was just a brief widening.
                self.route_checkpoint = 1 if self.route_checkpoint == CP4_PICKUP else 0
                self.garage_heading = self.cp4_saved_heading
                self.force_log = True
                return False  # steer from the fresh narrow stripe on this same tick
        else:
            self.cp4_narrow_count = 0
            self.filtered_centroid = None
        self.command_heading(ROUTE_BASE_RAD_S)
        return True

    def cp4_gap(self, now):
        # The printed tangent has about 150 mm of white before the next stripe.
        dt = ticks_diff(now, self.garage_last_us)
        self.garage_last_us = now
        self.garage_distance += max(0.0, self.speed) * dt / 1000000
        if self.garage_distance >= 0.25 or ticks_diff(now, self.route_bias_until) >= 0:
            self.finish('CP4_EXIT_MISSED')
            return
        if not self.cleared:
            if self.surface != WHITE:
                self.white_since = None
            elif self.white_since is None:
                self.white_since = now
            elif ticks_diff(now, self.white_since) >= 60000:
                self.cleared = True
                self.filtered_centroid = None
        elif self.garage_distance >= 0.035:
            # Either the stripe or the CP5 marker can confirm the gap pickup.
            if self.surface == LINE:
                self.bar_streak = max(0, self.bar_streak) + 1
            elif self.surface == BAR:
                self.bar_streak = min(0, self.bar_streak) - 1
            else:
                self.bar_streak = 0
            if self.bar_streak == 2 or self.bar_streak == -BAR_CONFIRM_SAMPLES:
                self.route_checkpoint = 6  # CP6 is next after either pickup
                self.garage_distance = 0.0
                self.cleared = self.surface == LINE
                self.bar_streak = 0
                self.force_log = True
                self.last_line_us = self.route_bias_until = now
                self.command_heading(ROUTE_BASE_RAD_S * SLALOM_SPEED_SCALE)
                return
        self.command_heading(ROUTE_BASE_RAD_S)

    def route_motion(self, now):
        if self.route_checkpoint in (0, CP4_MERGE, CP4_PICKUP) and self.cp4_entry(now):
            return
        if self.route_checkpoint == 1:
            # Observe yaw without changing the steering reference while on the loop.
            self.cp4_turn += self.settings['lane_direction'] * wrap_angle(self.heading - self.cp4_prev)
            self.cp4_prev = self.heading
            if (self.cp4_turn >= 2*pi - CP4_EXIT_TOL_RAD
                    and abs(wrap_angle(self.heading - self.cp4_entry_heading)) <= CP4_EXIT_TOL_RAD):
                self.route_checkpoint = CP4_GAP
                self.force_log = True
                self.garage_heading = self.cp4_entry_heading
                self.garage_last_us = now
                self.garage_distance = 0.0
                self.white_since = None
                self.cleared = False
                self.bar_streak = 0
                self.route_bias_until = ticks_add(now, 4500000)
        if self.route_checkpoint == CP4_GAP:
            self.cp4_gap(now)
            return
        if self.route_checkpoint >= 6:
            dt = ticks_diff(now, self.garage_last_us)
            self.garage_last_us = now
            if self.route_checkpoint >= 8:
                back_to_finish(self, now, dt)
                return
            self.garage_distance += max(0.0, self.speed) * dt / 1000000

        if self.route_checkpoint == 7:
            # The incoming CP7 straight runs opposite the CP4 tangent.
            if self.garage_distance > 0.26 or ticks_diff(now, self.cp7_deadline) >= 0:
                self.finish('CP7_TIP_MISSED')
                return
            if self.surface != WHITE:
                self.white_since = None
            # The exit needs fresh ink on the final straight before a white edge.
            if self.cleared and self.garage_distance >= 0.10 and self.surface in (LINE, BAR):
                self.cp7_tip_armed = True
            if self.surface == BAR:
                self.last_line_us = now
                if self.cleared and self.garage_distance >= 0.10:
                    # The CP7 dot is wider than the stripe. Hold the tangent.
                    self.command_heading(ROUTE_CURVE_RAD_S * SLALOM_SPEED_SCALE)
                else:
                    self.shared['stamp_us'] = now
                return
            if self.cleared and self.garage_distance >= 0.10 and self.surface != LINE:
                since_ink = ticks_diff(now, self.last_line_us)
                if self.surface == WHITE and self.cp7_tip_armed and (
                        self.white_since is not None or since_ink < ROUTE_LINE_LOSS_US):
                    self.command_wheels(0.0, 0.0)
                    if self.white_since is None:
                        self.white_since = now
                        self.force_log = True
                    elif ticks_diff(now, self.white_since) >= 60000:
                        if abs(wrap_angle(self.heading - self.garage_heading)) <= 0.35:
                            brake_at_tip(self, now)
                        else:
                            self.finish('CP7_OFF_HEADING')
                elif since_ink >= ROUTE_LINE_LOSS_US:
                    self.finish('CP7_LINE_LOST')
                else:
                    # A weak stripe can look UNKNOWN for several frames. Keep
                    # advancing on the straight so the row can reach fresh ink.
                    self.command_heading(ROUTE_CURVE_RAD_S * SLALOM_SPEED_SCALE)
                return

        if self.surface == LINE:
            self.cleared = True
            self.bar_streak = 0
            self.last_line_us = now
            base = (ROUTE_CURVE_RAD_S if abs(self.last_centroid) >= 9.0
                    else ROUTE_BASE_RAD_S)
            if self.route_checkpoint >= 6:
                base *= SLALOM_SPEED_SCALE
            correction = max(-ROUTE_STEERING_MAX, min(
                ROUTE_STEERING_MAX, ROUTE_LINE_KP * self.last_centroid))
            self.command_wheels(base - correction, base + correction)
            return

        if self.surface == BAR:
            self.last_line_us = now
            self.bar_streak += 1
            if self.bar_streak >= 50:
                self.finish('BAR_STUCK')
                return
            if self.cleared and self.bar_streak >= BAR_CONFIRM_SAMPLES:
                self.cleared = False
                self.force_log = True
                if self.route_checkpoint == 6 and self.garage_distance >= CP7_MERGE_MIN_M:
                    self.route_checkpoint = 7
                    self.garage_distance = 0.0
                    self.garage_heading = wrap_angle(self.cp4_entry_heading + pi)
                    self.cp7_deadline = ticks_add(now, 8000000)
                    self.cp7_tip_armed = False
                    self.white_since = None
            self.shared['stamp_us'] = now
            return

        if ticks_diff(now, self.last_line_us) >= ROUTE_LINE_LOSS_US:
            self.finish('ROUTE_LINE_LOST')
        else:
            base = ROUTE_CURVE_RAD_S
            if self.route_checkpoint >= 6:
                base *= SLALOM_SPEED_SCALE
            self.command_heading(base)

"""Straight diagonal finish from the CP7 dot to CP8. Distances are in metres."""
from math import pi, sqrt
from time import ticks_add, ticks_diff
from imu import wrap_angle

CENTER, STOPPED, TURN, SETTLE, BACK = 8, 9, 10, 11, 12
# At the far white edge the front sensor is one dot radius beyond CP7.
CENTER_M = 0.085 - 0.0125
# CP7 (400, 500) to CP8 (100, 800), measured at the axle.
BACK_M = 0.230  # CP8 reverse target after the turn, in metres.


def phase(r, state, now, limit_us):
    r.route_checkpoint = state
    r.cp7_deadline = ticks_add(now, limit_us)
    r.white_since = None
    r.force_log = True


def brake_at_tip(r, now):
    # The archived caller already stopped on white. Only run after confirmation.
    r.garage_distance = max(0.0, r.speed) * ticks_diff(now, r.white_since) / 1000000
    # Reserve the finish rows here, leaving the logger alone on the way to CP7.
    r.data['count'] = min(r.data['count'], r.capacity - 15)
    r.shared['garage_reverse_feedback'] = True
    phase(r, CENTER, now, 4000000)


def back_to_finish(r, now, dt):
    state = r.route_checkpoint
    if ticks_diff(now, r.cp7_deadline) >= 0:
        r.finish('CP8_TIMEOUT')
        return

    if state == CENTER:
        r.garage_distance += r.speed * dt / 1000000
        if r.garage_distance < CENTER_M:
            r.command_heading(1.15)
        else:
            r.shared['garage_reverse_feedback'] = 'zero_pwm'
            r.command_wheels(0.0, 0.0)
            phase(r, STOPPED, now, 1500000)
        return

    if state == STOPPED or state == SETTLE:
        # Both wheels must be at rest, even if their average is already zero.
        r.command_wheels(0.0, 0.0)
        left, right = r.shared['wheel_velocity']
        if abs(left) > 0.25 or abs(right) > 0.25 or abs(r.rate) > 0.12:
            r.white_since = None
        elif r.white_since is None:
            r.white_since = now
        elif ticks_diff(now, r.white_since) >= 160000:
            if state == STOPPED:
                r.garage_heading = wrap_angle(r.heading - 43 * pi / 180)
                r.shared['garage_reverse_feedback'] = True
                phase(r, TURN, now, 6000000)
                r.command_wheels(1.6, -1.6)
            elif abs(wrap_angle(r.heading - r.garage_heading)) > 0.25:
                r.finish('CP8_HEADING_LOST')
            else:
                # Same negative wheel control as v19. Start the odometer here.
                r.shared['garage_reverse_feedback'] = False
                r.garage_distance = 0.0
                phase(r, BACK, now, 20000000)
                r.command_heading(-0.50)
        return

    if state == TURN:
        # Positive remaining angle means clockwise. Taper without pulsing
        # or turning back. Allow about one degree for coast at the end.
        remaining = wrap_angle(r.heading - r.garage_heading)
        if remaining > 1.0:
            r.finish('CP8_HEADING_LOST')
        elif remaining > 0.018:
            speed = max(0.8, min(1.6, 6.4 * remaining))
            if speed < 1.6 and r.shared['setpoints'][0] >= 1.6:
                r.force_log = True
            r.command_wheels(speed, -speed)
        else:
            r.shared['garage_reverse_feedback'] = 'zero_pwm'
            r.command_wheels(0.0, 0.0)
            phase(r, SETTLE, now, 1500000)
        return

    # Steering is limited to +/-0.12 rad/s. Both wheel targets stay negative.
    previous = r.garage_distance
    r.garage_distance -= r.speed * dt / 1000000
    if r.garage_distance >= BACK_M:
        r.finish('CP8_COMPLETE')
    elif abs(wrap_angle(r.heading - r.garage_heading)) > 0.25:
        r.finish('CP8_HEADING_LOST')
    elif r.garage_distance < -0.02:
        r.finish('CP8_WRONG_WAY')
    else:
        r.command_heading(-0.50)
        if previous < 0.010 <= r.garage_distance or previous < 0.100 <= r.garage_distance:
            r.force_log = True

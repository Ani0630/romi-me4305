import gc
gc.collect()
from taskmotor import TaskMotor
gc.collect()
from tasklane import TaskLane
gc.collect()
from taskuser import TaskUser
gc.collect()
from pyb import Pin, Timer, USB_VCP
from machine import I2C
import cotask
from motor import MotorDriver
from encoder import Encoder
from closedloop import ClosedLoop
gc.collect()
from line_sensor import LineSensor
from imu import BNO055, startup_calibration as imu_calibration

BUILD_ID = 'cp8-optical-ram-9'
BATTERY_VOLTAGE = 8.26  # PWM reference
VOLTAGE_LIMIT = 4.0      #symmetric command limit, also bounded by the battery
MOTOR_PERIOD_MS = 10     #wheel velocity task period
UI_PERIOD_MS = 0
LINE_PERIOD_MS = 20
LINE_LOG_PERIOD_MS = 100
LINE_MAX_SECONDS = 180
BASE_SPEED = 5.0        #trial setting; verify on the driving surface
LINE_KP = 0.04          #tracks the R200 curve without crossing the line
WHEEL_KP = 1.5
WHEEL_KI = 0.5
LINE_FILTER_ALPHA = 0.22       #reject centroid noise without excessive lag
VELOCITY_FILTER_ALPHA = 0.25   #reduce encoder count-to-count tremor
WHEEL_ACCEL_LIMIT = 8.0        #gentler starts and steering transitions
STEERING_LIMIT = 2.5
WHEEL_SPEED_LIMIT = 7.5
TRIAL_SECONDS = 2.0
PREP_SECONDS = 0.5
COUNTS_PER_REV = 1440.0  #nominal quadrature counts per wheel revolution
LEFT_MOTOR_SIGN = -1    #positive effort drives toward the sensor array
RIGHT_MOTOR_SIGN = -1
LEFT_ENCODER_SIGN = -1
RIGHT_ENCODER_SIGN = -1

#lane-change starting values; tune on the supplied track
LANE_BASE_RAD_S = 3.0
WHEEL_RADIUS_M = 0.035
LANE_SPACING_M = 0.200
LANE_DIRECTION = -1       #1 left, -1 right; one working direction is sufficient
LANE_RATE_RAD_S = 0.15
YAW_KP = 1.0
DEPARTURE_SECONDS = 1.5
MANEUVER_TIMEOUT_S = 18.0
LANE_RUN_TIMEOUT_S = 180.0
MAX_YAW_RAD = 0.65
WHITE_LEVEL = 0.20
LINE_LEVEL = 0.30
LINE_LOSS_MS = 300
BLACK_LEVELS = (0.50,) * 13
CLEAR_MS = 60


def main():
    left_motor = right_motor = None
    user_task = None
    sensor = None
    left_data, right_data = {}, {}
    line_data = {}
    emergency = None
    try:
        pwm_tim = Timer(4, freq=20_000)
        left_motor = MotorDriver(Pin.cpu.B6, Pin.cpu.C11, Pin.cpu.C10, pwm_tim, 1,
                                 direction=LEFT_MOTOR_SIGN)
        right_motor = MotorDriver(Pin.cpu.B7, Pin.cpu.D2, Pin.cpu.C12, pwm_tim, 2,
                                  direction=RIGHT_MOTOR_SIGN)
        left_motor.disable()
        right_motor.disable()
        cotask.task_list.pri_list.clear()

        sensor = LineSensor()
        print('BUILD', BUILD_ID)
        print('CALIBRATION READY')
        from sensor_calibrate import startup_calibration
        calibration = startup_calibration(sensor, auto_load=True)
        import sys
        del startup_calibration
        sys.modules.pop('sensor_calibrate', None)
        gc.collect()
        #white sda pb9, light gray scl pb8, magenta reset pb5
        reset = Pin(Pin.cpu.B5, Pin.OUT_PP, value=1)
        imu = BNO055(I2C(1, freq=400000), reset)
        imu_calibration(imu)
        gc.collect()

        left_encoder = Encoder(Timer(1, prescaler=0, period=65535), Pin.cpu.A8, Pin.cpu.A9)
        right_encoder = Encoder(Timer(3, prescaler=0, period=65535), Pin.cpu.C6, Pin.cpu.C7)
        bumper_pins = (Pin.cpu.B12, Pin.cpu.B11, Pin.cpu.B2,
                       Pin.cpu.B15, Pin.cpu.B14, Pin.cpu.B13)
        bumpers = tuple(Pin(pin, Pin.IN, Pin.PULL_UP) for pin in bumper_pins)
        go_button = Pin(Pin.cpu.C13, Pin.IN, Pin.PULL_DOWN)

        left_start, right_start = [False], [False]
        left_ready, right_ready = [False], [False]
        exit_flag = [False]
        left_request = dict(mode='OPEN', duty_pct=30.0, setpoint_rad_s=3.0, kp=WHEEL_KP, ki=WHEEL_KI,
                            motor_sign=LEFT_MOTOR_SIGN)
        right_request = dict(left_request, motor_sign=RIGHT_MOTOR_SIGN)
        limit = min(VOLTAGE_LIMIT, BATTERY_VOLTAGE)
        config = dict(battery_V=BATTERY_VOLTAGE,
                      build_id=BUILD_ID,
                      voltage_min_V=-limit, voltage_max_V=limit,
                      motor_period_ms=MOTOR_PERIOD_MS, ui_period_ms=UI_PERIOD_MS,
                      motor_priority=2, ui_priority=0,
                      duration_s=TRIAL_SECONDS, prep_s=PREP_SECONDS,
                      counts_per_rev=COUNTS_PER_REV,
                      line_period_ms=LINE_PERIOD_MS, line_priority=1,
                      line_log_period_ms=LINE_LOG_PERIOD_MS,
                      line_max_seconds=LINE_MAX_SECONDS, line_timeout_ms=100,
                      line_filter_alpha=LINE_FILTER_ALPHA,
                      velocity_filter_alpha=VELOCITY_FILTER_ALPHA,
                      wheel_accel_limit_rad_s2=WHEEL_ACCEL_LIMIT,
                      steering_limit_rad_s=STEERING_LIMIT,
                      wheel_max_rad_s=WHEEL_SPEED_LIMIT,
                      left_motor_sign=LEFT_MOTOR_SIGN, right_motor_sign=RIGHT_MOTOR_SIGN,
                      left_encoder_sign=LEFT_ENCODER_SIGN, right_encoder_sign=RIGHT_ENCODER_SIGN)
        config.update(lane_base_rad_s=LANE_BASE_RAD_S, wheel_radius_m=WHEEL_RADIUS_M,
                      lane_spacing_m=LANE_SPACING_M, lane_direction=LANE_DIRECTION,
                      lane_rate_rad_s=LANE_RATE_RAD_S, yaw_kp=YAW_KP,
                      departure_s=DEPARTURE_SECONDS, maneuver_timeout_s=MANEUVER_TIMEOUT_S,
                      lane_run_timeout_s=LANE_RUN_TIMEOUT_S, max_yaw_rad=MAX_YAW_RAD,
                      white_level=WHITE_LEVEL, line_level=LINE_LEVEL,
                      line_loss_ms=LINE_LOSS_MS,
                      black_levels=BLACK_LEVELS, clear_ms=CLEAR_MS,
                      encoder_timeout_ms=100, max_update_ms=100)
        line = dict(start_flag=[False], ready_flag=[False], active=False,
                    motor_running=[False, False], setpoints=[0.0, 0.0],
                    stamp_us=0, fault='', mode='P', base_rad_s=BASE_SPEED,
                    line_kp=LINE_KP, duration_s=TRIAL_SECONDS,
                    wheel_kp=WHEEL_KP, wheel_ki=WHEEL_KI)
        line.update(wheel_velocity=[0.0, 0.0], velocity_stamp_us=[0, 0],
                    velocity_valid=[False, False])

        left_task = TaskMotor(left_motor, left_encoder, ClosedLoop(), left_start,
                              left_ready, left_data, exit_flag, left_request,
                              config, encoder_sign=LEFT_ENCODER_SIGN, line=line, side=0)
        right_task = TaskMotor(right_motor, right_encoder, ClosedLoop(), right_start,
                               right_ready, right_data, exit_flag, right_request,
                               config, encoder_sign=RIGHT_ENCODER_SIGN, line=line, side=1)
        line_task = TaskLane(sensor, imu, line, line_data, exit_flag, config,
                             calibration, bumpers)
        user_task = TaskUser(USB_VCP(), left_start, right_start, left_ready, right_ready,
                            left_data, right_data, exit_flag, left_request, right_request,
                            line=line, line_data=line_data, go_button=go_button)

        for obj, name, priority, period in ((left_task, 'Left Motor', 2, MOTOR_PERIOD_MS),
                                          (right_task, 'Right Motor', 2, MOTOR_PERIOD_MS),
                                          (line_task, 'Line', 1, LINE_PERIOD_MS),
                                          (user_task, 'User', 0, UI_PERIOD_MS)):
            cotask.task_list.append(cotask.Task(obj.run(), name=name, priority=priority,
                                               period=period, profile=False))

        while True:
            cotask.task_list.pri_sched()
    except KeyboardInterrupt:
        emergency = 'ABORTED'
    except SystemExit:
        pass
    except Exception:
        emergency = 'FAILED'
        raise
    finally:
        #disable motors before printing
        if left_motor is not None:
            left_motor.disable()
        if right_motor is not None:
            right_motor.disable()
        if sensor is not None:
            sensor.deinit()
        # Free the scheduler frames before adding diagnostics to the REPL.
        cotask.task_list.pri_list.clear()
        gc.collect()
        fault = line_data.get('error', '')
        if user_task is not None and user_task.line.get('fault'):
            fault = user_task.line['fault']
        if fault:
            print('Control fault:', fault)
        global last_line, last_fault
        try:
            last_line = line_data
            last_fault = fault
        except MemoryError:
            # A globals dictionary resize must not hide the original exception.
            pass
        if emergency:
            for i, (name, data) in enumerate((('left', left_data), ('right', right_data),
                                               ('line', line_data))):
                if (data.get('status') == 'RUNNING'
                        or (user_task is not None and i in user_task.active)):
                    print('END {},{},{}'.format(name, emergency, data.get('count', 0)))
        print('Program exited safely.')


if __name__ == '__main__':
    main()

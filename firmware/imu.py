from math import pi
from struct import unpack_from
from pyb import delay
import json


CONFIG = 0x00
IMUPLUS = 0x08
UNITS = 0x80
AXIS_MAP = 0x24
AXIS_SIGN = 0x00
HEADING_SIGN = -1
YAW_SIGN = -1
SCALE = pi / (180 * 16)  #16 counts per degree or degree/second
MOUNTING = 'reported 90 deg clockwise in plane; flat, chip up assumed'


def wrap_angle(angle):
    return (angle + pi) % (2 * pi) - pi


def valid_profile(profile):
    return (isinstance(profile, (list, bytes, bytearray))
            and len(profile) == 22
            and all(type(value) is int and 0 <= value <= 255
                    for value in profile))


class BNO055:

    def __init__(self, i2c, reset_pin=None, address=0x28,
                 heading_sign=HEADING_SIGN, yaw_sign=YAW_SIGN, mounting=MOUNTING):
        if heading_sign not in (-1, 1) or yaw_sign not in (-1, 1):
            raise ValueError('IMU signs must be -1 or 1')
        self.i2c = i2c
        self.address = address
        self.heading_sign = heading_sign
        self.yaw_sign = yaw_sign
        self.mounting = mounting
        self._byte = bytearray(1)
        self._data = bytearray(4)
        self._view = memoryview(self._data)
        self.mode = None
        self.heading = 0.0
        self.yaw_rate = 0.0

        if reset_pin is not None:
            reset_pin.low()
            delay(20)
            reset_pin.high()
        delay(1000)
        self._write(0x07, 0)
        if self._read(0x00) != 0xA0:
            raise RuntimeError('BNO055 chip ID is not 0xA0')

        self.set_mode(CONFIG)
        self._write(0x3E, 0x00)
        delay(10)
        for register, value in ((0x3B, UNITS), (0x41, AXIS_MAP),
                                (0x42, AXIS_SIGN)):
            self._write(register, value)
            if self._read(register) != value:
                raise RuntimeError('IMU configuration did not match')
        self.set_mode(IMUPLUS)

    def _read(self, register):
        self.i2c.readfrom_mem_into(self.address, register, self._byte)
        return self._byte[0]

    def _write(self, register, value):
        self._byte[0] = value
        self.i2c.writeto_mem(self.address, register, self._byte)

    def set_mode(self, mode):
        #startup only; mode changes must not block a scheduled task
        if mode not in (CONFIG, IMUPLUS):
            raise ValueError('Use CONFIG or IMUPLUS')
        self._write(0x3D, mode)
        delay(30)  #at least 19 ms into config, 7 ms into fusion
        if self._read(0x3D) & 0x0F != mode:
            raise RuntimeError('IMU mode change failed')
        self.mode = mode

    def update(self):
        #gyro z and heading are adjacent registers
        if self.mode != IMUPLUS:
            raise RuntimeError('IMU is not in IMUPLUS mode')
        self.i2c.readfrom_mem_into(self.address, 0x18, self._view)
        gyro_z, heading = unpack_from('<hh', self._view)
        self.heading = (self.heading_sign * heading * SCALE) % (2 * pi)
        self.yaw_rate = self.yaw_sign * gyro_z * SCALE
        return self.heading, self.yaw_rate

    def calibration_status(self):
        value = self._read(0x35)
        return ((value >> 6) & 3, (value >> 4) & 3,
                (value >> 2) & 3, value & 3)

    def get_profile(self):
        status = self.calibration_status()
        if status[1] != 3 or status[2] != 3:
            raise RuntimeError('Gyro and accelerometer must both reach 3')
        old_mode = self.mode
        self.set_mode(CONFIG)
        try:
            profile = bytearray(22)
            self.i2c.readfrom_mem_into(self.address, 0x55, profile)
            return list(profile)
        finally:
            self.set_mode(old_mode)

    def set_profile(self, profile):
        if not valid_profile(profile):
            raise ValueError('Calibration must contain 22 integer bytes')
        old_mode = self.mode
        self.set_mode(CONFIG)
        try:
            data = bytes(profile)
            self.i2c.writeto_mem(self.address, 0x55, data)
            check = bytearray(22)
            self.i2c.readfrom_mem_into(self.address, 0x55, check)
            if bytes(check) != data:
                raise RuntimeError('IMU calibration readback failed')
        finally:
            self.set_mode(old_mode)

    def settings(self):
        return dict(mode=IMUPLUS, units=UNITS, axis_map=AXIS_MAP,
                    axis_sign=AXIS_SIGN, yaw_axis='z', address=self.address,
                    heading_sign=self.heading_sign, yaw_sign=self.yaw_sign,
                    mounting=self.mounting)


def load_calibration(imu, filename='imu_calibration.json'):
    try:
        with open(filename, 'r') as file:
            data = json.load(file)
    except (OSError, ValueError):
        return False

    if not isinstance(data, dict):
        return False
    stored = data.get('config')
    expected = imu.settings()
    if not isinstance(stored, dict):
        return False
    stored = dict(stored)
    #software output signs do not change the sensor's offset registers
    for key in ('heading_sign', 'yaw_sign'):
        if stored.get(key) not in (-1, 1):
            return False
        stored.pop(key)
        expected.pop(key)
    if (data.get('version') != 1 or stored != expected
            or data.get('gyro_cal') != 3 or data.get('accel_cal') != 3
            or not valid_profile(data.get('profile'))):
        return False
    imu.set_profile(data['profile'])
    return True


def save_calibration(imu, filename='imu_calibration.json'):
    profile = imu.get_profile()
    data = dict(version=1, config=imu.settings(), gyro_cal=3, accel_cal=3,
                profile=profile)
    with open(filename, 'w') as file:
        json.dump(data, file)


def startup_calibration(imu, filename='imu_calibration.json', force=False):
    #call before scheduling, with both motors disabled
    if not force and load_calibration(imu, filename):
        print('Loaded IMU calibration:', filename)
        return 'loaded'

    print('IMU calibration needed. Ctrl+C stops.')
    print('Keep Romi still until G=3.')
    print('Then hold still a few seconds in each of six positions:')
    print('flat, upside down, nose up, nose down, left side, right side.')
    print('Move slowly between positions. Wait for G=3 and A=3.')
    print('Magnetometer calibration is not needed in IMUPLUS.')
    while True:
        system, gyro, accel, mag = imu.calibration_status()
        print('G={} A={}'.format(gyro, accel))
        if gyro == 3 and accel == 3:
            save_calibration(imu, filename)
            print('Saved IMU calibration:', filename)
            return 'saved'
        delay(1000)

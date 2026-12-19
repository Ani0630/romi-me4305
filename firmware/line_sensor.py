from array import array
from pyb import ADC, Pin, Timer
from line_calibration import validate_calibration


#printed sensor channels 1 through 13; odd wires yellow, even wires blue
CHANNELS = tuple(range(1, 14))
PIN_NAMES = ('C0', 'C4', 'C1', 'C5', 'C2', 'A1', 'C3',
             'A0', 'A4', 'A6', 'B0', 'A7', 'B1')
#sensor 6 uses pa1, sensor 8 uses pa0; encoder moved to pc6/pc7
SAMPLES = 5
SAMPLE_RATE = 5000
MIN_SPAN = 100


class LineSensor:
    def __init__(self):
        self.channels = CHANNELS
        self.pin_names = PIN_NAMES
        self.adcs = tuple(ADC(getattr(Pin.cpu, pin)) for pin in PIN_NAMES)
        self.buffers = tuple(array('H', [0] * SAMPLES) for _ in CHANNELS)
        self.raw = [0.0] * 13
        self.weights = [0.0] * 13
        self.white = None
        self.spans = None
        self.positions = None
        self.total_weight = 0.0
        self.timer = Timer(6, freq=SAMPLE_RATE)

    def read_raw(self):
        if not ADC.read_timed_multi(self.adcs, self.buffers, self.timer):
            raise RuntimeError('ADC acquisition overrun')
        for i in range(13):
            self.raw[i] = sum(self.buffers[i]) / SAMPLES
        #this list is reused; copy it if readings need to be stored
        return self.raw

    def capture_average(self, batches=100):
        if batches < 1:
            raise ValueError('Capture needs at least one batch')
        for _ in range(5):
            self.read_raw()
        totals = [0.0] * 13
        for _ in range(batches):
            readings = self.read_raw()
            for i in range(13):
                totals[i] += readings[i]
        return [value / batches for value in totals]

    def set_calibration(self, calibration):
        validate_calibration(calibration, self.channels, MIN_SPAN)
        channel1_left = calibration.get('channel1_left')
        if not isinstance(channel1_left, bool):
            raise ValueError('Calibration needs the sensor 1 left/right setting')
        self.white = list(calibration['white'])
        self.spans = [b - w for b, w in zip(calibration['black'], self.white)]
        #positive is romi's left; channel 7 is at the center
        direction = 1 if channel1_left else -1
        self.positions = tuple(direction * (24 - 4 * i) for i in range(13))

    def normalized(self, readings=None):
        if self.white is None:
            raise ValueError('Load or capture calibration first')
        if readings is None:
            readings = self.read_raw()
        for i in range(13):
            value = (readings[i] - self.white[i]) / self.spans[i]
            self.weights[i] = min(1.0, max(0.0, value))
        return self.weights

    def centroid(self, readings=None):
        if self.white is None:
            raise ValueError('Load or capture calibration first')
        if readings is None:
            readings = self.read_raw()
        white, spans = self.white, self.spans
        weights, positions = self.weights, self.positions
        total = weighted_sum = 0.0
        #normalize and accumulate in one pass without temporary generators
        for i in range(13):
            value = (readings[i] - white[i]) / spans[i]
            if value < 0.0:
                value = 0.0
            elif value > 1.0:
                value = 1.0
            weights[i] = value
            total += value
            weighted_sum += positions[i] * value
        self.total_weight = total
        if total == 0:
            return None
        return weighted_sum / total

    def deinit(self):
        self.timer.deinit()

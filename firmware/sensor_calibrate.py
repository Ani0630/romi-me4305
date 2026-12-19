from pyb import Pin, delay
from line_sensor import LineSensor, MIN_SPAN
from line_calibration import save_calibration, load_calibration


CALIBRATION_FILE = 'line_calibration.json'
CAPTURE_BATCHES = 100


def ask_choice(prompt, choices):
    while True:
        answer = input(prompt).strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt
        if answer in choices:
            return answer
        print('Enter one of: ' + ', '.join(choices))


def print_calibration(sensor, calibration):
    print('\nCH   PIN     WHITE     BLACK      SPAN')
    for channel, pin, white, black in zip(sensor.channels, sensor.pin_names,
                                         calibration['white'], calibration['black']):
        print('{:2d}   P{:<3}  {:8.1f}  {:8.1f}  {:8.1f}'.format(
            channel, pin, white, black, black - white))


def startup_calibration(sensor, filename=CALIBRATION_FILE, auto_load=False):
    #call with motors disabled, before starting the scheduler
    print('\nRomi sensor calibration')
    print('Use the mounted sensor and the supplied track paper.')
    print('Load only if paper, height, lighting and emitter settings are unchanged.')
    if auto_load:
        calibration = load_calibration(filename, sensor.channels, MIN_SPAN)
        sensor.set_calibration(calibration)
        print('Loaded', filename)
        return calibration
    while True:
        choice = ask_choice('[c] Calibrate  [l] Load saved  [q] Quit: ', ('c', 'l'))
        if choice == 'c':
            break
        try:
            calibration = load_calibration(filename, sensor.channels, MIN_SPAN)
            sensor.set_calibration(calibration)
        except (OSError, ValueError, KeyError, TypeError) as error:
            print('Cannot use saved calibration:', error)
            continue
        print_calibration(sensor, calibration)
        print('Loaded', filename)
        return calibration

    print('\nUse Romi\'s left/right as viewed from behind, facing forward.')
    side = ask_choice('Is printed sensor 1 on the [l]eft or [r]ight? ', ('l', 'r'))
    input('\nPlace ALL 13 sensors over the BLACK corner patch. Press Enter: ')
    print('Capturing black; hold still.')
    delay(250)
    black = sensor.capture_average(CAPTURE_BATCHES)

    input('\nPlace ALL 13 sensors over a WHITE patch. Press Enter: ')
    print('Capturing white; hold still.')
    delay(250)
    white = sensor.capture_average(CAPTURE_BATCHES)

    calibration = {'channels': list(sensor.channels), 'black': black, 'white': white,
                   'channel1_left': side == 'l'}
    print_calibration(sensor, calibration)
    #validate before saving; the extra key keeps the centroid orientation
    sensor.set_calibration(calibration)
    save_calibration(filename, calibration, sensor.channels, MIN_SPAN)
    print('Saved', filename)
    return calibration


def main():
    left_sleep = Pin(Pin.cpu.C10, Pin.OUT_PP, value=0)
    right_sleep = Pin(Pin.cpu.C12, Pin.OUT_PP, value=0)
    sensor = None
    try:
        sensor = LineSensor()
        startup_calibration(sensor)
    except KeyboardInterrupt:
        print('\nCalibration stopped.')
    finally:
        left_sleep.low()
        right_sleep.low()
        if sensor is not None:
            sensor.deinit()


if __name__ == '__main__':
    main()

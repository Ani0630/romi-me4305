
import argparse
import csv
import json
from datetime import datetime
from math import isfinite, isclose
from pathlib import Path
from time import monotonic, sleep

import serial
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


# ============================================================
# PC SETTINGS
# ============================================================

SERIAL_PORT = "COM3"       # Change to your Nucleo's COM port
BAUDRATE = 115200
OUTPUT_FOLDER = Path("results")

MOTOR_HEADER = (
    "time_s,setpoint_rad_s,velocity_rad_s,"
    "voltage_V,position_counts,duty_pct"
)

LINE_HEADER = (
    "time_s,centroid_mm,total_weight,"
    "left_setpoint_rad_s,right_setpoint_rad_s"
)


# ============================================================
# SERIAL COMMUNICATION
# ============================================================

class Link:

    def __init__(self, port, log):

        # Open USB serial connection to the Nucleo
        self.ser = serial.Serial(
            port,
            BAUDRATE,
            timeout=0.1,
            write_timeout=1
        )

        self.log = log
        self.buffer = bytearray()

    def send(self, text):

        # Send a command to TaskUser
        self.log.write("TX " + repr(text) + "\n")
        self.log.flush()

        self.ser.write(text.encode("ascii"))

    def read_line(self, seconds=15):

        deadline = monotonic() + seconds

        while monotonic() < deadline:

            if b"\n" in self.buffer:

                raw, rest = self.buffer.split(b"\n", 1)
                self.buffer = bytearray(rest)

                text = raw.decode(
                    "ascii", errors="replace"
                ).strip()

                print(text)

                self.log.write("RX " + text + "\n")
                self.log.flush()

                return text

            # MicroPython REPL prompt
            if self.buffer.endswith(b">>> "):
                self.buffer.clear()
                return ">>>"

            waiting = self.ser.in_waiting
            chunk = self.ser.read(
                min(max(waiting, 1), 256)
            )

            self.buffer.extend(chunk)

            if len(self.buffer) > 8192:
                raise RuntimeError(
                    "Serial buffer overflow"
                )

        raise TimeoutError(
            "Nucleo did not respond in time"
        )

    def expect(self, expected, seconds=15):

        deadline = monotonic() + seconds

        while monotonic() < deadline:

            remaining = deadline - monotonic()

            line = self.read_line(
                max(0.01, remaining)
            )

            if line == expected:
                return

            if (
                line.startswith(
                    ("ERROR", "BUSY", "END ")
                )
                or "Traceback" in line
            ):
                raise RuntimeError(line)

        raise TimeoutError(
            "Expected: " + expected
        )

    def close(self):
        self.ser.close()


# ============================================================
# INPUT VALIDATION
# ============================================================

def number_text(value):

    # Avoid scientific notation because 'e'
    # is the firmware exit command.
    if not isfinite(value):
        raise ValueError("Setting must be finite")

    text = format(value, ".8f").rstrip("0").rstrip(".")

    if text in ("", "-0"):
        text = "0"

    if value != 0 and float(text) == 0:
        raise ValueError("Setting is too small")

    return text


def set_number(link, command, prompt, label, value):

    # Tell firmware which setting to change
    link.send(command)

    # Wait for numeric-entry prompt
    link.expect(prompt)

    # Send the requested value
    link.send(number_text(value) + "\r")

    # Confirm firmware accepted the value
    deadline = monotonic() + 10

    while monotonic() < deadline:

        line = link.read_line(
            max(0.01, deadline - monotonic())
        )

        if line.startswith(label + " "):

            applied = float(line.split()[1])

            if not isclose(
                applied, value,
                rel_tol=1e-6,
                abs_tol=1e-8
            ):
                raise ValueError(
                    label + " mismatch"
                )

            link.expect("READY")
            return

        if line.startswith(("ERROR", "BUSY", "END ")):
            raise RuntimeError(line)

    raise TimeoutError(
        "Firmware did not acknowledge " + label
    )


# ============================================================
# START FIRMWARE
# ============================================================

def start_firmware(link):

    # Interrupt any currently running program
    link.send("\x03")

    sleep(0.5)

    # Discard startup output from the old run
    link.ser.reset_input_buffer()
    link.buffer.clear()

    # Soft-reset the Nucleo
    link.send("\x04")

    deadline = monotonic() + 30
    launched = False

    while monotonic() < deadline:

        line = link.read_line(
            max(0.01, deadline - monotonic())
        )

        if line == "CALIBRATION READY":

            # Reuse the saved line-sensor calibration.
            # Only valid if the physical setup has not changed.
            link.send("l\r")

        elif line == ">>>":

            if launched:
                raise RuntimeError(
                    "Firmware stopped before starting"
                )

            # Launch main.py if the board is at REPL
            link.send(
                'exec(open("main.py").read())\r'
            )

            launched = True

        elif line == "ME 4305 Romi Velocity Test Interface":

            link.expect("READY", seconds=30)
            return

        elif (
            "Cannot use saved calibration:" in line
            or "Traceback" in line
        ):
            raise RuntimeError(
                "Firmware or calibration error: " + line
            )

    raise TimeoutError(
        "Firmware startup timed out"
    )


# ============================================================
# COLLECT CSV DATA FROM NUCLEO
# ============================================================

def collect_dataset(link, name, mode, header, seconds):

    rows = []
    metadata = {}
    started = False
    header_seen = False
    status = None

    deadline = monotonic() + seconds + 30

    while monotonic() < deadline:

        line = link.read_line(
            max(0.01, deadline - monotonic())
        )

        # Wait for the beginning of the experiment
        if line.startswith("BEGIN "):

            if line != "BEGIN {},{}".format(name, mode):
                raise RuntimeError(
                    "Unexpected experiment: " + line
                )

            started = True
            continue

        if not started:
            if line.startswith(("ERROR", "END ")):
                raise RuntimeError(line)
            continue

        # Configuration metadata begins with #
        if line.startswith("# "):

            if not header_seen:
                key, value = line[2:].split("=", 1)

                if key in metadata:
                    raise ValueError(
                        "Duplicate metadata: " + key
                    )

                metadata[key] = value

            continue

        # Detect the CSV header
        if line == header:
            header_seen = True
            continue

        # Experiment finished
        if line.startswith("END "):

            parts = line[4:].split(",")

            if len(parts) != 3 or parts[0] != name:
                raise RuntimeError(
                    "Invalid END message: " + line
                )

            status = parts[1]
            reported_count = int(parts[2])

            if reported_count != len(rows):
                raise ValueError(
                    "Sample count mismatch"
                )

            break

        # Parse numerical sample rows
        if header_seen and line:

            fields = line.split(",")

            if len(fields) != len(header.split(",")):
                raise ValueError(
                    "Invalid data row: " + line
                )

            row = []

            for field in fields:

                # Undefined line centroids are represented
                # by nan in the firmware.
                value = float(field)
                row.append(value)

            rows.append(row)

    if status is None:
        raise TimeoutError(
            "Experiment did not finish"
        )

    if not header_seen or not rows:
        raise RuntimeError(
            "No usable experiment samples"
        )

    # Check time is nonnegative and strictly increasing
    for i, row in enumerate(rows):

        if not isfinite(row[0]) or row[0] < 0:
            raise ValueError("Invalid sample time")

        if i and row[0] <= rows[i - 1][0]:
            raise ValueError(
                "Sample times are not increasing"
            )

        # Allow NaN only in the centroid column
        for j, value in enumerate(row):

            if (
                not isfinite(value)
                and not (
                    name == "line"
                    and j == 1
                )
            ):
                raise ValueError(
                    "Invalid numeric sample"
                )

    if status != "COMPLETE":
        raise RuntimeError(
            "{} experiment ended: {}".format(
                name, status
            )
        )

    # Validate PI motor metadata and voltage limits
    if name != "line":

        if metadata.get("mode") != mode:
            raise ValueError("Motor mode mismatch")

        if "ki" not in metadata:
            raise ValueError(
                "Firmware did not report Ki"
            )

        battery = float(metadata["battery_V"])
        low = float(metadata["voltage_min_V"])
        high = float(metadata["voltage_max_V"])

        if not 0 < battery or not -battery <= low < high <= battery:
            raise ValueError("Invalid voltage limits")

        for row in rows:

            t, target, measured, voltage, position, duty = row

            if not low - 1e-4 <= voltage <= high + 1e-4:
                raise ValueError("Voltage exceeded limit")

            expected_duty = 100 * voltage / battery

            if not isclose(
                duty, expected_duty,
                abs_tol=1e-3
            ):
                raise ValueError(
                    "PWM duty does not match voltage"
                )

            # PI uses integral history, so checking only
            # Kp * current_error is not sufficient.

    return {
        "name": name,
        "mode": mode,
        "rows": rows,
        "metadata": metadata,
        "status": status
    }


# ============================================================
# SAVE MOTOR PLOTS
# ============================================================

def plot_motor(path, data):

    rows = data["rows"]

    time = [r[0] for r in rows]
    setpoint = [r[1] for r in rows]
    velocity = [r[2] for r in rows]
    voltage = [r[3] for r in rows]

    # Plot measured velocity and commanded voltage
    fig, axes = plt.subplots(
        2, 1,
        figsize=(9, 6),
        sharex=True
    )

    axes[0].plot(
        time, velocity,
        label="Measured velocity"
    )

    if data["mode"] in ("P", "PI"):

        axes[0].plot(
            time, setpoint,
            "--",
            label="Target velocity"
        )

    axes[0].set_ylabel("Velocity [rad/s]")
    axes[0].grid(True)
    axes[0].legend()

    axes[1].plot(
        time, voltage,
        label="Motor voltage"
    )

    axes[1].set_ylabel("Voltage [V]")
    axes[1].set_xlabel("Time [s]")
    axes[1].grid(True)
    axes[1].legend()

    kp = data["metadata"].get("kp", "?")
    ki = data["metadata"].get("ki", "?")

    fig.suptitle(
        "{} motor | {} control | Kp={} Ki={}".format(
            data["name"].title(),
            data["mode"],
            kp,
            ki
        )
    )

    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


# ============================================================
# SAVE LINE-FOLLOWING PLOTS
# ============================================================

def plot_line(path, data):

    rows = data["rows"]

    time = [r[0] for r in rows]
    centroid = [r[1] for r in rows]
    left = [r[3] for r in rows]
    right = [r[4] for r in rows]

    fig, axes = plt.subplots(
        2, 1,
        figsize=(9, 6),
        sharex=True
    )

    # Centroid shows line position relative to Romi
    axes[0].plot(
        time, centroid,
        label="Line centroid"
    )

    axes[0].axhline(
        0,
        linestyle="--",
        label="Centered"
    )

    axes[0].set_ylabel("Centroid [mm]")
    axes[0].grid(True)
    axes[0].legend()

    # These are wheel-speed requests, not measured speeds
    axes[1].plot(
        time, left,
        label="Left wheel setpoint"
    )

    axes[1].plot(
        time, right,
        label="Right wheel setpoint"
    )

    axes[1].set_ylabel("Setpoint [rad/s]")
    axes[1].set_xlabel("Time [s]")
    axes[1].grid(True)
    axes[1].legend()

    meta = data["metadata"]

    fig.suptitle(
        "Lab 6 Line Following | Line Kp={} | "
        "Wheel Kp={} | Wheel Ki={}".format(
            meta.get("line_kp", "?"),
            meta.get("wheel_kp", "?"),
            meta.get("wheel_ki", "?")
        )
    )

    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)


# ============================================================
# SAVE CSV, JSON AND PNG FILES
# ============================================================

def save_dataset(folder, data):

    name = data["name"]
    mode = data["mode"]

    stem = "{}_{}".format(name, mode.lower())

    csv_path = folder / (stem + ".csv")
    json_path = folder / (stem + ".json")
    png_path = folder / (stem + ".png")

    header = (
        LINE_HEADER
        if name == "line"
        else MOTOR_HEADER
    )

    # Save numeric data
    with csv_path.open(
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.writer(file)

        writer.writerow(header.split(","))
        writer.writerows(data["rows"])

    # Save configuration metadata
    with json_path.open(
        "w",
        encoding="utf-8"
    ) as file:

        json.dump(
            {
                "name": name,
                "mode": mode,
                "status": data["status"],
                "metadata": data["metadata"],
                "sample_count": len(data["rows"])
            },
            file,
            indent=2
        )

    # Save experiment plot
    if name == "line":
        plot_line(png_path, data)
    else:
        plot_motor(png_path, data)

    print("Saved:", csv_path)
    print("Saved:", json_path)
    print("Saved:", png_path)


# ============================================================
# MAIN EXPERIMENT
# ============================================================

def main():

    parser = argparse.ArgumentParser(
        description="ME4305 Lab 6 Auto Plotter"
    )

    parser.add_argument(
        "--mode",
        choices=["open", "p", "pi", "line"],
        default="line"
    )

    parser.add_argument(
        "--motor",
        choices=["left", "right"],
        default="left"
    )

    parser.add_argument("--port", default=SERIAL_PORT)

    parser.add_argument("--duty", type=float, default=30.0)
    parser.add_argument("--setpoint", type=float, default=3.0)

    parser.add_argument("--kp", type=float, default=1.5)
    parser.add_argument("--ki", type=float, default=0.0)

    parser.add_argument("--base", type=float, default=2.0)
    parser.add_argument("--line-gain", type=float, default=0.08)
    parser.add_argument("--seconds", type=float, default=2.0)

    args = parser.parse_args()

    # Validate requested settings before contacting hardware
    ranges = {
        "duty": (-100, 100),
        "setpoint": (-50, 50),
        "kp": (0, 20),
        "ki": (0, 20),
        "base": (0, 3),
        "line_gain": (0, 1),
        "seconds": (0.2, 120)
    }

    for key, (low, high) in ranges.items():

        value = getattr(args, key)

        if not isfinite(value) or not low <= value <= high:
            parser.error("Invalid " + key)

        number_text(value)

    if args.base == 0:
        parser.error("Base speed must be positive")

    # Create unique folder for this experiment
    folder = (
        OUTPUT_FOLDER
        / datetime.now().strftime(
            "%Y-%m-%d_%H-%M-%S_%f"
        )
    )

    folder.mkdir(parents=True, exist_ok=False)

    with (folder / "settings.json").open("w") as file:
        json.dump(vars(args), file, indent=2)

    link = None

    try:

        with (folder / "serial_log.txt").open(
            "w", encoding="utf-8"
        ) as log:

            link = Link(args.port, log)

            start_firmware(link)

            if args.mode == "line":

                # Outer line-following P gain
                set_number(
                    link, "g",
                    "Enter line Kp [(rad/s)/mm]:",
                    "LINE_KP", args.line_gain
                )

                # Base forward wheel speed
                set_number(
                    link, "a",
                    "Enter line base speed [rad/s]:",
                    "BASE", args.base
                )

                # Inner wheel PI gains
                set_number(
                    link, "p",
                    "Enter Kp [V/(rad/s)]:",
                    "KP", args.kp
                )

                set_number(
                    link, "k",
                    "Enter Ki [V/rad]:",
                    "KI", args.ki
                )

                set_number(
                    link, "t",
                    "Enter line duration [s]:",
                    "DURATION", args.seconds
                )

                # Start line following
                link.send("f")
                link.expect("START line,P")

                data = collect_dataset(
                    link,
                    "line",
                    "P",
                    LINE_HEADER,
                    args.seconds
                )

            else:

                # Select motor controller mode
                mode = {
                    "open": "OPEN",
                    "p": "P",
                    "pi": "PI"
                }[args.mode]

                command = {
                    "OPEN": "o",
                    "P": "c",
                    "PI": "m"
                }[mode]

                link.send(command)
                link.expect("MODE " + mode)
                link.expect("READY")

                if mode == "OPEN":

                    set_number(
                        link, "d",
                        "Enter duty cycle [%]:",
                        "DUTY", args.duty
                    )

                else:

                    set_number(
                        link, "v",
                        "Enter velocity [rad/s]:",
                        "SETPOINT", args.setpoint
                    )

                    set_number(
                        link, "p",
                        "Enter Kp [V/(rad/s)]:",
                        "KP", args.kp
                    )

                    set_number(
                        link, "k",
                        "Enter Ki [V/rad]:",
                        "KI", args.ki
                    )

                # Run both motors with identical settings; firmware sends
                # left and right datasets sequentially, each followed by READY.
                link.send("b")
                link.expect("START left,{}".format(mode))
                link.expect("START right,{}".format(mode))
                left_data = collect_dataset(link, "left", mode, MOTOR_HEADER, 2.0)
                link.expect("READY")
                right_data = collect_dataset(link, "right", mode, MOTOR_HEADER, 2.0)
                data = left_data if args.motor == "left" else right_data

            link.expect("READY")

            save_dataset(folder, data)

            # Request safe firmware shutdown
            link.send("e")

            deadline = monotonic() + 10

            while monotonic() < deadline:

                line = link.read_line(
                    max(0.01, deadline - monotonic())
                )

                if line == "Program exited safely.":
                    break

            else:
                raise TimeoutError(
                    "Firmware shutdown not confirmed"
                )

    finally:
     if link is not None:
        try:
            # Request firmware shutdown before closing USB
            link.send("e")
        except Exception:
            pass
        finally:
            link.close()

    print("Finished.")
    print("Results folder:", folder.resolve())


if __name__ == "__main__":

    try:
        main()

    except KeyboardInterrupt:
        print("Interrupted. Verify motors are stopped.")

    except Exception as error:
        print("Experiment failed:", error)
        print("Check the serial log and stop Romi safely.")

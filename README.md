# Autonomous Romi — ME 4305

A MicroPython control project for a differential-drive Romi navigating a multi-stage course using reflectance sensing, wheel encoders, an IMU, and bumper switches. Developed by team mecha22 for the Fall 2026 final demonstration.

**Project portfolio:** https://ani0630.github.io/romi-me4305/ *(will work after this repository is created and GitHub Pages is enabled from `/docs`)*

## Contents

- `docs/` — static project portfolio and trial photograph.
- `firmware/main.py` — hardware initialization, settings, task construction, and cooperative scheduler.
- `firmware/tasklane.py`, `taskgarage.py`, `taskroute.py` — lane change, garage/cup, loop and later route behavior.
- `firmware/taskline.py`, `taskmotor.py`, `closedloop.py` — line sensing/control and wheel control.
- `firmware/line_sensor.py`, `encoder.py`, `motor.py`, `imu.py` — hardware drivers.
- `firmware/*calibration*` — sensor calibration code and saved values from the supplied robot.
- `firmware/*_source.py` and `*.mpy` — source copies where supplied and compiled MicroPython modules. Some compiled `rr_*` modules were supplied without source.
- `firmware/PC_auto_plotter_baseline.py` — optional host-side plotting program.

## Setup and reproducibility

The supplied archive is a snapshot of the demo build, not a complete independent installation. A compatible MicroPython-enabled Nucleo and matching Romi hardware and wiring are required; see `main.py` for motor, encoder, bumper, I2C and button pins. Confirm the exact board and MicroPython firmware version before rebuilding or deploying. The `.mpy` files are firmware-version dependent; corresponding source files exist for `taskuser`, `wheeltest`, and `cp8finish`, but not for all supplied compiled modules.

**Missing dependency:** `main.py` imports `cotask`, which was not present in the supplied archive. Obtain the course's compatible `cotask` module and any dependencies it requires before running. Preserve `teach1.bin` and the provided `.mpy` files until their use is verified. The calibration JSON files are specific to the original hardware and setup; check or recapture calibration for a different robot or surface. The source includes explicit motor and encoder sign conventions and a battery-voltage reference, which must match the actual robot.

Once a compatible firmware and missing dependencies are installed, copy the required firmware files and valid calibration data to the board. At startup the program loads or requests sensor calibration and prepares the IMU; use the onboard user button or the supported wireless serial interface to start a run. Do not connect a USB cable during a scored run. Confirm actual startup commands and calibration procedures on the hardware before another operator relies on this handoff.

## Publishing and outstanding work

This package assumes the repository will be named `romi-me4305` under `Ani0630`. If you use a different name or repository, update both links in `docs/index.html` and the portfolio link above. In GitHub repository Settings → Pages, choose deployment from the default branch and the `/docs` folder. Add the official demonstration video and three additional trial URLs to the portfolio, verify the official result and spreadsheet entries, and check the links and video permissions before submitting the repository URL to Canvas.

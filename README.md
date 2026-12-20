# 1D Ball Balancer

A 40 cm ball-and-beam rig that keeps a table tennis ball at a set position. It runs on an ESP32-S3 with a VL53L0X time-of-flight sensor for the ball position, an IMU for the beam angle and an MG996R servo that tilts the beam through a push rod. This was my first mechatronics project.

![The finished rig](docs/images/photo.jpg)

**Status:** finished. The rig balances the ball, but with a visible oscillation of a few centimetres. The reasons are measured and described below. A second version that fixes the mechanical limits is in progress.

## How it works

- **Sensing:** The VL53L0X at the left end measures the distance to the ball. A 3-sample median filter and a 2-state Kalman filter (position, velocity) smooth the readings. The filter predicts with a rolling model of a hollow sphere, including rolling friction and damping.
- **Beam angle:** An IMU on the beam measures the real tilt (complementary filter, 200 Hz). It is used for calibration and to see how far the servo lags behind the command.
- **Actuator:** The MG996R tilts the beam through a push rod with a 608 bearing as the joint, so the servo gearbox carries no side load.
- **Control:** Two controllers, switchable at runtime:
  - PD with feedforward: predicts the ball 40 ms ahead to cover the servo lag and adds a feedforward tilt from the reference motion and friction
  - classic PID with anti-windup
- **Calibration:** Because the push rod is non-linear and the servo has backlash, a sweep against the IMU builds a lookup table from servo pulse width to beam angle. It also measures the backlash and is stored in flash.

![CAD model](docs/images/cad.png)

## Hardware

| Part | Notes |
|---|---|
| ESP32-S3 dev board | |
| VL53L0X time-of-flight sensor | on its own I2C bus |
| 6-axis IMU (MPU-6500 compatible, WHO_AM_I = 0x70) | read with direct register access, standard MPU-6050 libraries don't detect it |
| MG996R servo | needs its own 5 V supply, from USB it causes brownout resets |
| 608ZZ bearings | beam pivot and push rod joint |
| 3D-printed parts | rail, upright, push rod, sensor bracket |
| 40 mm table tennis ball | |

### Wiring

| Signal | ESP32-S3 pin |
|---|---|
| Servo PWM | GPIO 14 |
| IMU SDA / SCL (Wire, 100 kHz) | GPIO 9 / 8 |
| IMU AD0 | GPIO 12 (low, address 0x68) |
| ToF SDA / SCL (Wire1, 400 kHz) | GPIO 6 / 7 |
| ToF XSHUT | GPIO 4 |

Servo ground and ESP32 ground must be connected.

## Firmware

`firmware/Ballbalancer/Ballbalancer.ino`, Arduino IDE with the ESP32 board package. Libraries: `ESP32Servo`, `Adafruit_VL53L0X`.

Commands over the serial monitor (115200 baud):

| Command | What it does |
|---|---|
| `cal` | sweep the servo against the IMU, build the angle table, measure backlash, save to flash |
| `level` | hold the beam level for 3.5 s and store the IMU offset |
| `ff` / `pid` | start balancing with PD + feedforward or with PID |
| `sp 20` | set point in cm (4 to 36) |
| `p 0.24`, `i 0.04`, `d 0.28` | change gains |
| `bench` | run the test sequence (hold, step, sine) and print a CSV log |
| `save` | store gains in flash |
| `off` | stop and level the beam |

First start: `cal`, then `level`, then `ff`.

## Results

A 22 s run with PD + feedforward: hold at 16 cm, step to 28 cm, then a sine wave.

![Benchmark](docs/images/benchmark.png)

| | |
|---|---|
| Mean absolute error | 3.0 cm |
| RMS error | 3.7 cm |
| Largest error | 9.7 cm |
| Sample rate | 27.8 Hz |

What the plot shows:

- **Servo lag:** the measured angle (b) lags the command by 100 to 200 ms and overshoots. That causes the slow oscillation around the set point.
- **Rail friction:** after the step the ball stops at about 23 cm instead of 28 cm, while the beam sits at about +1.2 degrees. The layer lines of the printed rail hold the ball, and PD + feedforward has no integral term to push through.
- **Sensor range:** above 30 cm the time-of-flight readings scatter, because the 25 degree cone of the sensor starts to see the rail walls. The Kalman filter still stays smooth.
- **Sine start:** starting the sine at full speed makes the feedforward term jump.

The full write-up with the model and the analysis is in the [report](docs/report.pdf) (2 pages).

## Analysing your own runs

1. Send `bench` and copy the serial output into a file `bench.txt`.
2. Put it next to `analysis/analyze_benchmark.m` and run the script in MATLAB.
3. It prints the error metrics and the step response and exports the three-panel plot as PDF and PNG.

## What I would change

| Problem | Fix |
|---|---|
| servo lag and backlash | stepper motor or a motor with encoder |
| friction on the printed rail | smooth rail, for example aluminium rods |
| time-of-flight scatter at the far end | narrower sensor (VL53L1X) or a camera |
| feedforward jump | ramp the reference speed up from zero |

These are the starting points for the second version.

## Files

| Path | Content |
|---|---|
| `firmware/Ballbalancer/` | ESP32-S3 firmware |
| `analysis/` | MATLAB script for benchmark logs |
| `docs/report.pdf` | 2-page project report |
| `docs/images/` | photo, CAD render, benchmark plot |

## License

MIT, see [LICENSE](LICENSE).

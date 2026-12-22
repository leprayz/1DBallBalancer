<div align="center">

# 1D Ball Balancer (V1)

**A servo, a distance sensor and an ESP32-S3 balance a table tennis ball on a printed rail.**

Built by **Robert Kruckenhauser** · [LinkedIn](https://www.linkedin.com/in/robert-kruckenhauser-477a55371/) · [Email](mailto:rob.kruckenhauser@gmail.com)

![ESP32-S3](https://img.shields.io/badge/ESP32--S3-Arduino-E7352C?logo=espressif&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-firmware-00599C?logo=cplusplus&logoColor=white)
![Python](https://img.shields.io/badge/Python-analysis-3776AB?logo=python&logoColor=white)
![MATLAB](https://img.shields.io/badge/MATLAB-analysis-0076A8)
![Inventor](https://img.shields.io/badge/CAD-Inventor-F9B52B)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

<img src="docs/images/photo.jpg" alt="The finished balancer: green ball on a blue printed rail, servo, push rod and ESP32-S3 on a breadboard" width="900">

[Results](#results) · [How it works](#how-it-works) · [What's inside](#whats-inside) · [Mechanics](#mechanics) · [Build it](#build-it)

**The next version is here: [1D Ball Balancer V2](https://github.com/leprayz/1DBallBalancerV2)**

</div>

My first mechatronics project: own CAD, electronics, firmware and data analysis. It balances the ball, and its benchmark showed what to change in V2.

| 40 cm | 28 Hz | 3.0 cm |
|:---:|:---:|:---:|
| printed rail, tilted by a servo | control loop, one step per sensor reading | mean error over a 22 s benchmark |

## Results

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/bench_dark.png">
  <img src="docs/images/bench_light.png" alt="Ball position over time in the benchmark: hold, step and sine" width="900">
</picture>

The ball stays on the rail but never settles. The recorded data shows why:

| Limit | Measured | Fix in V2 |
|---|---|---|
| Servo | beam follows the command 220 ms late | stepper with belt drive, delay prediction |
| Rail | friction stops the ball 5.3 cm short of the target | two aluminium rods |
| Sensor | noise grows from 0.9 to 3.1 cm along the rail | webcam |

Full analysis: [results](docs/results.md) · [two-page report](docs/report.pdf)

## How it works

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/loop_dark.svg">
  <img src="docs/images/loop_light.svg" alt="Control loop: distance sensor, median filter, Kalman filter, controller, servo, beam and ball" width="900">
</picture>

A distance sensor at the end of the rail sees the ball. A Kalman filter with a rolling-ball model estimates position and speed, and the controller sets the tilt. More in the [firmware guide](docs/firmware.md).

## What's inside

| Area | In this project |
|---|---|
| **Mechanics** | Inventor model, 3D-printed parts, servo with lever and push rod |
| **Electronics** | ESP32-S3, VL53L0X time-of-flight sensor and IMU on two separate I2C buses |
| **Firmware** | C++: Kalman filter, outlier rejection, settings stored in flash |
| **Control** | PD with feedforward or PID, switchable while running |
| **Calibration** | The beam measures its own angle table and backlash with the IMU |
| **Analysis** | Built-in benchmark, evaluated in Python and MATLAB |

## Mechanics

<img src="docs/images/orbit.gif" alt="Turning 3D model of the balancer" width="900">

The servo tilts the beam through a lever and a push rod, which keeps side loads off its gearbox. The beam turns on a 608 bearing, and the curved rail keeps the ball in front of the sensor.

<img src="docs/images/cad_linkage.png" alt="3D model from the back with servo, lever and push rod" width="900">

## Build it

1. **Get the parts and wire them:** [hardware guide](docs/hardware.md)
2. **Flash:** [`Ballbalancer.ino`](firmware/Ballbalancer/Ballbalancer.ino) with the Arduino IDE (libraries: ESP32Servo, Adafruit_VL53L0X)
3. **Calibrate and balance:** serial monitor at 115200 baud, then `cal`, `level`, `ff`
4. **Move the ball:** `sp 20` sets the target in cm, all commands are in the [firmware guide](docs/firmware.md#serial-commands-115200-baud)

The CAD and STL files of this version are not in the repository.

## License

[MIT](LICENSE)

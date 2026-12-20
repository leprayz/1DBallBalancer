# 1D Ball Balancer

A ball-on-beam balancer: a servo tilts a 40 cm channel to keep a table tennis ball at a set position. A time-of-flight sensor measures the ball, an IMU measures the beam angle, an ESP32-S3 runs the Kalman filter and the controller. This was my first mechatronics project, and the benchmark log of the finished rig is evaluated in detail below.

![Turntable](docs/images/orbit.gif)

**Status:** finished. The rig balances the ball but oscillates by a few centimetres. The measured causes are servo delay (220 ms), friction on the printed rail and sensor noise at the far end. They are the reason for the [next version](#next-version).

## Overview

- ESP32-S3 with a VL53L0X time-of-flight sensor (ball position) and an IMU (beam angle)
- 2-state Kalman filter with a rolling model of a hollow sphere, 3-sample median in front
- Two controllers, switchable at runtime: PD with feedforward and PID
- Calibration against the IMU: angle lookup table and backlash measurement, stored in flash
- Printed channel on a central upright, MG996R servo tilting it through a push rod
- Built-in benchmark that logs a CSV, evaluated with a Python or MATLAB script

| | |
|---|---|
| Track length | 40 cm, set points 4 to 36 cm |
| Beam range | +-10 degrees |
| Sample rate | 27.8 Hz (sensor limited) |
| Mean error in the benchmark | 3.0 cm |
| Servo delay | 220 ms |

## Pictures

| | |
|---|---|
| ![Built rig](docs/images/photo.jpg) | ![CAD](docs/images/cad_iso.png) |
| ![Linkage](docs/images/cad_linkage.png) | ![Side view](docs/images/cad_side.png) |

Renders are from the Inventor model, orange for the moving printed parts and dark grey for the fixed ones.

## Results

A 22 s run with PD and feedforward: hold at 16 cm, step to 28 cm, sine around 22 cm. Full evaluation in [docs/results.md](docs/results.md).

![Benchmark](docs/images/bench_overview.png)

| Phase | Mean abs. error | RMS error | Largest error |
|---|---|---|---|
| whole run | 3.02 cm | 3.68 cm | 9.72 cm |
| hold at 16 cm | 1.98 cm | 2.46 cm | 4.89 cm |
| step to 28 cm | 5.07 cm | 5.23 cm | 9.72 cm |
| sine | 2.31 cm | 3.00 cm | 7.68 cm |

What the data shows:

| Finding | Number |
|---|---|
| limit cycle during hold | 0.65 Hz, 5.9 cm peak to peak |
| delay between servo command and measured angle | 220 ms, the firmware predicts 30 to 40 ms ahead |
| step: ball stalls short of the target | at 22.7 cm instead of 28 cm, beam held at +1.15 degrees |
| rolling friction on the printed rail | about 0.020 (firmware default 0.015) |
| sensor spread, 1 sigma | 0.9 cm below 20 cm, 3.1 cm beyond 30 cm |

## Documentation

- [Results](docs/results.md): the benchmark in detail, with the three failure causes
- [Hardware](docs/hardware.md): parts, mechanics, wiring, bring-up problems
- [Firmware](docs/firmware.md): signal chain, controllers, calibration, serial commands
- [Report](docs/report.pdf): the original 2-page write-up

## Reproduce the evaluation

```
python analysis/analyze_bench.py            # needs numpy and matplotlib
```

It reads `data/bench_run1.csv`, prints all numbers used in this README and rewrites the figures in `docs/images/`. `analysis/analyze_benchmark.m` does the metrics and a three-panel figure in MATLAB.

To record a new run, flash the firmware, run `cal`, `level` and `bench` over the serial monitor and save the output as a CSV.

## Next version

The data points at the mechanics, not at the filter or the control law, so the second version changes the hardware:

| Problem in V1 | V2 |
|---|---|
| servo delay and backlash | NEMA 17 stepper with a GT2 belt, no gearbox |
| friction on the printed channel | two anodised aluminium rods as the track |
| time-of-flight scatter at the far end | webcam with markers instead of the ToF sensor |
| feedforward jump when the sine starts | reference ramped up from zero speed |

## Files

| Path | Content |
|---|---|
| `firmware/Ballbalancer/` | ESP32-S3 firmware (Arduino) |
| `data/bench_run1.csv` | raw benchmark log |
| `analysis/` | evaluation scripts (Python and MATLAB) |
| `docs/` | documentation, report and images |

## License

MIT, see [LICENSE](LICENSE).

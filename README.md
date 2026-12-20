# 1D Ball Balancer (V1)

![Turntable](docs/images/orbit.gif)

A ball balancer with a servo, a time-of-flight sensor and an ESP32-S3. My first mechatronics project. The next version is in a separate repository.

![CAD model (left) and built rig (right)](docs/images/cad_vs_real.png)

## What it does

- Balances a 40 mm ball on a 40 cm rail
- Sensor: VL53L0X time-of-flight, plus an IMU for the beam angle
- Controller: PD with feedforward or PID, switchable in the serial console
- Calibration: `cal` and `level` against the IMU, stored in flash

## Results

Mean error 3.0 cm in a 22 s benchmark run. The ball oscillates because of servo delay (220 ms) and friction on the printed rail. Details: [docs/results.md](docs/results.md).

![Benchmark](docs/images/bench_overview.png)

## Files

| Path | Content |
|---|---|
| `firmware/Ballbalancer/` | ESP32-S3 firmware (Arduino) |
| `analysis/` | evaluation scripts (Python, MATLAB) |
| `data/bench_run1.csv` | benchmark log |
| `docs/` | hardware, firmware, results, report |

## Quick start

1. Flash `firmware/Ballbalancer/Ballbalancer.ino` (libraries: ESP32Servo, Adafruit_VL53L0X).
2. Open the serial monitor at 115200 baud, run `cal`, then `level`, then `ff`.
3. `sp 20` sets the target in cm.

Full command list: [docs/firmware.md](docs/firmware.md).

## License

MIT, see [LICENSE](LICENSE).

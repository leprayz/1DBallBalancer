# Firmware

`firmware/Ballbalancer/Ballbalancer.ino`, Arduino IDE with the ESP32 board package. Libraries: `ESP32Servo`, `Adafruit_VL53L0X`.

## Signal chain

```
VL53L0X (27.8 Hz) -> 3-sample median -> 2-state Kalman filter -> controller -> servo
IMU (200 Hz)      -> complementary filter -> beam angle (calibration, lag measurement, model input)
```

### Ball estimate

Position and velocity are estimated with a Kalman filter. The prediction step uses a rolling model of a hollow sphere:

```
x'' = ( g sin(theta) - mu g cos(theta) tanh(x' / v0) - b x' ) / (1 + k)
```

with k = 2/3 (hollow ball), rolling friction mu around the transition speed v0 and viscous damping b. The measurement noise grows with distance (`sigma = 0.25 + 0.025 z` cm) because the sensor gets worse at the far end, and readings further than 3.5 sigma from the prediction are rejected (at most three in a row).

### Controllers

Both run at the sensor rate and can be switched at runtime.

| | PD + feedforward | PID |
|---|---|---|
| position error | against a position predicted 40 ms ahead | against the estimate |
| feedforward | tilt needed for the reference acceleration, friction and damping | none |
| integral | none | with anti-windup, only above 0.3 cm error |
| gains | gains reduced by up to 35 % inside 2.2 cm | constant |

### Calibration

The push rod is non-linear and the servo has backlash, so a fixed degrees-per-microsecond factor leaves the beam tilted.

1. `cal` sweeps the servo in 25 us steps up and down against the IMU and stores a lookup table (pulse width against angle).
2. It finds the level position from both directions down to 1 us. Half the difference is the backlash.
3. `level` holds the beam level for 3.5 s and stores the remaining IMU mounting offset.

Table, backlash, offset and gains are saved in flash (NVS).

## Serial commands (115200 baud)

| Command | Function |
|---|---|
| `cal` | build the angle table and measure backlash |
| `level` | store the IMU offset |
| `ff` / `pid` | start balancing |
| `sp 20` | set point in cm (4 to 36) |
| `p 0.24`, `i 0.04`, `d 0.28` | gains |
| `bench` | hold, step and sine sequence, prints a CSV log |
| `save` | store gains |
| `off` | stop, beam to level |

First start: `cal`, `level`, `ff`.

## Benchmark log

`bench` prints one row per measurement:

```
t_ms, ctrl, sp_cm, raw_cm, pos_cm, vel_cms, ff_deg, p_deg, i_deg, d_deg, out_deg, pitch_deg, mode
```

Copy the output into a file and evaluate it with `analysis/analyze_bench.py` (Python) or `analysis/analyze_benchmark.m` (MATLAB). The result of the recorded run is in [results.md](results.md).

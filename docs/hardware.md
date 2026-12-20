# Hardware

## Parts

| Part | Qty | Notes |
|---|---|---|
| ESP32-S3 dev board | 1 | on a breadboard |
| VL53L0X time-of-flight sensor | 1 | long-range mode, 25 degree field of view, mounted at the left end of the rail |
| 6-axis IMU, MPU-6500 compatible | 1 | WHO_AM_I = 0x70, on the beam |
| MG996R servo | 1 | needs its own 5 V supply |
| 608 bearings | 3 | beam pivot and push rod joint |
| M4 x 6 socket screws | 6 | |
| M3 x 16 socket screws | 2 | |
| M3 x 8 socket screw | 1 | |
| M4 x 16 socket screw | 1 | |
| M3.5 / M4 nuts | 1 / 1 | |
| table tennis ball, 40 mm | 1 | hollow, rolling model uses k = 2/3 |
| 5 V supply with shared ground | 1 | for the servo |

Printed parts: base plate (`Stützenbasis`), upright (`HauptStütze`), servo holder, centre rail (`MittelBahn`), two side rails (`Nebenbahnv2`), two lever halves (`hebel`, `hebel2`), pivot nut and screw, sensor bracket (`tofsensorattachmentv2`). The CAD files of this version are not part of the repository, the renders are in the README.

## Mechanics

![Linkage](images/cad_linkage.png)

- The beam is 40 cm long and sits on a central upright with a 608 bearing as pivot.
- The servo does not sit on the pivot. It tilts the beam through a lever and a push rod that ends in a second 608 bearing. That keeps side loads off the servo gearbox and reduces the step size at the rail.
- The curved channel keeps the ball on the centre line, so the sensor always looks at it.
- Set points are limited to 4 to 36 cm so the ball stays clear of both ends.
- The beam is limited to +-10 degrees in firmware.

![Side view](images/cad_side.png)

## Wiring

| Signal | ESP32-S3 pin |
|---|---|
| servo PWM | GPIO 14 |
| IMU SDA / SCL | GPIO 9 / 8 (bus `Wire`, 100 kHz) |
| IMU AD0 | GPIO 12, driven low (address 0x68) |
| ToF SDA / SCL | GPIO 6 / 7 (bus `Wire1`, 400 kHz) |
| ToF XSHUT | GPIO 4, driven high |

Two I2C buses, because the IMU and the ToF sensor blocked each other on a shared bus.

## Two bring-up problems

- **Brownouts.** Driving the MG996R from USB reset the ESP32 whenever the servo moved. A separate 5 V supply with a common ground fixed it.
- **IMU not detected.** The chip answers with WHO_AM_I = 0x70 (MPU-6500 register map), not 0x68. Common MPU-6050 libraries reject it, so the firmware reads and writes the registers directly.

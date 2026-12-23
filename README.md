# MPU-6500 orientation visualizer

3D orientation visualizer for the MPU-6500 IMU. An ESP32-C3 reads the raw registers over I2C, runs a complementary filter on-device and streams the angles to a Python/OpenGL renderer. No sensor libraries, register-level access only.

![The 3D box following the board](docs/demo.gif)

<details>
<summary><b>Full demo video (66 s)</b>: all view modes, sensor wire pulled, USB unplugged</summary>

[https://github.com/user-attachments/assets/YOUR-LINK](https://github.com/user-attachments/assets/74eca651-37f5-4537-8f9b-b9ebadbedef0)

</details>

## Features

- Live 3D box that follows the board, with roll, pitch and yaw
- Four view modes: gyro-only, accel-only, fused, and a comparison of all three
- The box changes colour when the sensor or the USB link is lost
- Reconnects by itself after a USB unplug
- Gyro bias calibration at every boot and every time USB connection is re-established, with a stillness check

## Hardware

- ESP32-C3-DevKitC-02
- MPU-6500 breakout (GY-9250 style), I2C address 0x68

![Wiring schematic: MPU-6500 breakout to ESP32-C3-DevKitC-02](docs/wiring.png)

| MPU-6500 | ESP32-C3 | Note |
| --- | --- | --- |
| VCC | 3V3 | - |
| GND | GND | - |
| SDA | GPIO4 | Serial Data (I2C at 100 kHz) |
| SCL | GPIO5 | Serial Clock |
| AD0 | GND | Sets the address to 0x68 |
| FSYNC | GND | Unused, so tied to GND |

NCS is left unconnected and not tied to GND, tying it to GND switches the chip to SPI and it stops answering on I2C.

## How to run it

**Firmware**

1. Install the ESP32 board package in the Arduino IDE.
2. Open `firmware/imu_orientation/imu_orientation.ino`.
3. Select your board and port, then upload.
4. Close the Serial Monitor, because only one program can use the port at a time.

**Renderer** (Python 3.12, Windows PowerShell)

```
cd renderer
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
python window.py
```

Set `PORT` at the top of `serial_reader.py` to your ESP32's port first (default `COM5` on my device).

Keep the board still from power-up until the box turns sand-coloured. The gyro bias and the starting angles are measured during that time.

| Key | Action |
| --- | --- |
| 1 | Gyro-only |
| 2 | Accel-only (no yaw) |
| 3 | Fused (default) |
| 4 | Compare: fused box, cyan gyro-only outline, orange accel-only outline |
| R | Set the current yaw to zero |
| Esc | Quit |

| Box colour | Meaning |
| --- | --- |
| Sand | Everything is working |
| Red | The ESP32 is running, but the sensor has not answered for more than 100 ms |
| Grey | No data for more than 0.25 s: USB unplugged or the ESP32 is booting |

## How it works

Each loop, the ESP32 reads accelerometer and gyro in one 14-byte burst, removes the gyro bias, runs one filter step and sends one line. The PC only draws.

**Conventions:** right-handed axes, z up, rotation order ZYX (yaw, pitch, roll). Positive pitch means nose down. The firmware works in radians and converts to degrees only for the output.

**Angles from the accelerometer.** At rest it measures gravity, which gives roll and pitch but says nothing about yaw:

```
// ax, ay, az = sample[IDX_AX], sample[IDX_AY], sample[IDX_AZ]
rollAccel  = atan2f(ay, az)
pitchAccel = atan2f(-ax, sqrtf(ay*ay + az*az))
```

**Rates from the gyro.** The gyro measures rotation about the board's own axes (p, q, r). Once the board is tilted, those are no longer the rates of roll, pitch and yaw, so they are converted first:

```
// p, q, r    = gyro x, y, z in rad/s, bias removed
// sinR, cosR = sine and cosine of est[ROLL]
// tanP, cosP = tangent and cosine of est[PITCH], clamped to ±85°
eulerRates[ROLL]  = p + sinR * tanP * q + cosR * tanP * r
eulerRates[PITCH] = cosR * q - sinR * r
eulerRates[YAW]   = (sinR * q + cosR * r) / cosP
```

**The Blend:** Predict with the gyro, then move 4 % of the way toward the accelerometer:

```
// accWeight = 0.04, angleWrap() keeps angles within ±180°
rollGyro  = est[ROLL] + eulerRates[ROLL] * deltaT
rollDiff  = angleWrap(rollAccel - rollGyro)
est[ROLL] = angleWrap(rollGyro + accWeight * rollDiff)
```

Pitch works the same way, but is clamped to ±90° instead of wrapped. Yaw is only integrated, because there is nothing to correct it with (for example, a magnetometer).

**Serial output:** 115200 baud, about 90 lines per second, angles in degrees:

```
roll,pitch,yaw,gyroRoll,gyroPitch,accRoll,accPitch,flag
```

`flag` is 1 while the sensor is lost (happens when the burst-reads keep failing, and the time since the last good read is greater than 100ms) and the angles are frozen.

## Sensor configuration

| Register | Value | Effect |
| --- | --- | --- |
| GYRO_CONFIG (0x1B) | 0x00 | ±250 °/s, DLPF enabled |
| ACCEL_CONFIG (0x1C) | 0x00 | ±2 g |
| CONFIG (0x1A) | 0x03 | Gyro at 41 Hz bandwidth, 1 kHz internal rate |
| ACCEL_CONFIG2 (0x1D) | 0x03 | Accel at 41 Hz bandwidth |
| SMPLRT_DIV (0x19) | 0x09 | 100 Hz output rate |

Every register is read back after writing. If one does not match, the firmware stops and prints which one.

## Gyro bias calibration

The gyro is sampled in two back-to-back runs of 100 samples. If the two means of any axis differ by 0.1 °/s or more, the board moved and the run is rejected. After 5 failed retries the firmware halts. Otherwise the bias is the mean of both halves.

Why 200 samples are enough: gyro noise at rest has a standard deviation of about 0.04 °/s, so a 200-sample mean is accurate to about 0.003 °/s. That is far below the ~0.1 °/s the bias drifts afterwards as the chip warms up. A longer calibration would only lengthen the boot.

## Technical decisions

**The filter runs on the ESP32, not on the PC.** The time step is measured where the sample is read (dt = currentTime - prevTime is the time difference between the current read and the previous one), so USB and Windows delays cannot distort it. The filter also keeps running when the renderer is closed or lagging. *Cost:* every tuning change needs a reflash, and there is no raw data log for comparing filters.

**The accelerometer gets a weight of 0.04.** This sets how long the gyro is trusted before the accelerometer takes over: about 0.27 s at 90 Hz (24 steps total, each step is about 11ms). Drift is pulled back while accelerometer noise averages out. *Cost:* sliding the board still pulls the angles slightly.

**The bias check compares two halves instead of taking one average.** A single average cannot tell bias from motion. The bias is the same in both halves and cancels in the difference, while uneven motion does not. *Cost:* a slow, constant rotation looks like bias and is accepted.

**Gaps longer than 100 ms are not integrated.** After an outage, one rate multiplied by a long time step would invent rotation that never happened, so the angles hold instead. *Cost:* rotation during the gap is lost. Roll and pitch recover through the accelerometer, yaw does not.

## Measured results

Board flat and still:

| Measurement | Result |
| --- | --- |
| Gyro bias (x / y / z) | 2.94 / 4.85 / 0.86 °/s |
| Average rate after bias removal | within ±0.01 °/s on every axis |
| Gyro spread, min to max over 200 samples | 0.17 / 0.26 / 0.22 °/s |
| Accelerometer z | 1.08 g |
| Gyro-only drift in 60 s | about 0.3–0.65° warm, up to 2° cold |

## Known limits

- **Yaw drifts.** Gravity contains no yaw information, so correcting it would need a magnetometer.
- **Fast rotation is cut off at ±250 °/s.** The lost part never comes back for yaw and gyro-only.
- **Linear acceleration looks like tilt** to the accelerometer. Mode 2 shows this clearly.
- **Gimbal lock near ±90° pitch.** Roll and yaw cannot be separated there, and passing vertical leaves a yaw error.

## Hardware notes and debugging

- **Intermittent I2C errors** (NACKs, bus errors, corrupted samples that pass the length check) came from worn breadboard contacts on the 3V3 and GND rows. Moving to fresh rows fixed it. `i2cHealthCheck()` reads WHO_AM_I in a loop and counts failures: wiggle one wire at a time to find a bad contact.
- **I2C bus lockup:** resetting the ESP32 in the middle of a read can leave the MPU holding SDA low. Uploading again does not clear it, because the MPU stays powered. A full USB power cycle does.
- **`endTransmission(false)` always returns 0 on the ESP32 core.** It only queues the write, so it can never report a failure. The byte count from `requestFrom()` is the only sign that a read failed, and every read checks it.

## Status

- [x] Register-level I2C primitives (read, burst read, write with status)
- [x] Short-read rejection on every read: failures are reported, never passed on as data
- [x] WHO_AM_I check that tells no response from a wrong chip ID
- [x] Device reset sequence
- [x] Sensor config with write-back verification per register
- [x] Noise and bias statistics (min, max, mean per axis)
- [x] Gyro bias calibration at boot, with stillness check
- [x] I2C wiring diagnostics (bus scan, read-reliability counter)
- [x] Complementary filter
- [x] Serial output and Python renderer
- [x] Stale-data display (sensor lost, link lost)
- [x] Automatic serial reconnect
- [x] Demo modes: gyro-only, accel-only, fused, compare

## Future work

**Filter and firmware**

- [ ] Kalman filter, compared with this filter on the same motion
- [ ] Quaternions, to remove gimbal lock
- [ ] Ignore the accelerometer while the board is accelerating
- [ ] 6-position accelerometer calibration
- [ ] Magnetometer for absolute yaw
- [ ] I2C bus recovery with 9 clock pulses
- [ ] Log the chip temperature against bias drift

**Renderer**

- [ ] On-screen angles and axis labels
- [ ] Separate colours for USB lost and booting

## Use of AI

I designed and wrote the firmware, using Claude for code review and debugging. Claude wrote the I2C diagnostic functions for finding wiring faults, some of the final cleanup edits, and parts of the Python renderer (lighting, shadows, translucent box, arrowheads and ghost outlines), which I reviewed.

## References

- [MPU-6500 datasheet (product specification)](https://github.com/bolderflight/invensense-imu/blob/main/docs/MPU-6500-Datasheet.pdf)
- [MPU-6500 register map](https://github.com/bolderflight/invensense-imu/blob/main/docs/MPU-6500-Register-Map.pdf)
- [MPU-6500 product page (TDK InvenSense)](https://invensense.tdk.com/products/motion-tracking/6-axis/mpu-6500)

## License

See `LICENSE`.

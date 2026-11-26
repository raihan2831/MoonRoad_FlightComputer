# Mahony test logs

Recorded with `src/mahony_test/mahony.cpp` on a Pico 2 W with a BMI088 (I2C1, GP26/GP27).
Board flat, z towards the nose when the rocket stands upright.

## Columns

| Column | Unit | Meaning |
|---|---|---|
| ax, ay, az | g | Accelerometer, range ±24 g |
| gx, gy, gz | deg/s | Gyro with startup offsets removed, range ±2000 deg/s |
| dt | s | Time since the previous sample (target 0.010) |
| pitch_mahony | deg | Filter pitch (rotation about board y) |
| yaw_mahony | deg | Filter yaw (rotation about board x) |
| pitch_I, yaw_I | deg/s | Learned gyro bias, limited to ±1 |
| acc_ok | 0 or 1 | 1 when the acceleration magnitude was within 1 ± 0.1 g |

## Settings

- Loop and sensor output rate: 100 Hz
- KP = 0.5, KI = 0.05, I_LIMIT = 1 deg/s, ACC_TOL = 0.1 g
- Pitch from accelerometer: atan2(−ax, √(ay² + az²))
- Yaw from accelerometer: atan2(ay, az)

## Runs

### run1_rotations.csv
- Date: 26 Nov 2026, about 89 s, 8919 samples, no timing gaps
- 0 to 16 s still, then pitch about −78° and +77°, then yaw about −100° and +105°, then still
- Some unintended roll (gz up to about 200 deg/s) while changing grip
- No header line: the monitor was opened after the Pico had already started. First line deleted because it was cut off.
- Known issues visible: yaw is wrong near ±90° pitch, and a slow tail from false I learning after large moves

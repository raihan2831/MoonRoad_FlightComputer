/*
 * Mahony filter test, pitch and yaw. USB powered, IMU only.
 * Board: Pico 2 W, BMI088 on I2C1 (GP26 SDA, GP27 SCL) (31,32)
 *
 * Mounting: board flat when the rocket stands upright, z towards the nose.
 *   pitch: rotation about board Y, uses gyro Y with atan2(-ax, sqrt(ay^2 + az^2))
 *   yaw:   rotation about board X, uses gyro X with atan2( ay, az)
 *   (rotation about board Z is the rocket's roll, not estimated here)
 *
 * Accel correction runs only when |a| is within ACC_TOL of 1 g.
 * Otherwise the angle uses the gyro (with the learned bias) and I is frozen.
 *
 * Logging: one CSV line per loop (100 Hz).
 *   ax,ay,az in g; gx,gy,gz in deg/s with startup offsets removed; dt in s;
 *   then the filter outputs, for checking a replay against this run.
 *   Record with: pio device monitor -f log2file
 *
 */

#include <Arduino.h>
#include <Wire.h>

const uint8_t ACCEL = 0x19;
const uint8_t GYRO  = 0x69;

const float KP = 0.5f;
const float KI = 0.05f;
const float I_LIMIT = 1.0f;     // deg/s, max learned bias
const float ACC_TOL = 0.1f;     // g, allowed deviation from 1 g
const float RAD_TO_DEG_F = 57.2957795f;

float ax, ay, az;
float gx, gy, gz;
float gyroOffsetX = 0, gyroOffsetY = 0, gyroOffsetZ = 0;

// Pitch (rotation about board Y)
float pitchAccel = 0, pitchMahony = 0, pitchI = 0;
// Yaw (rotation about board X)
float yawAccel = 0, yawMahony = 0, yawI = 0;

uint32_t lastUs = 0;

void writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    Wire1.write(val);
    Wire1.endTransmission();
}

void readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
    Wire1.beginTransmission(addr);
    Wire1.write(reg);
    Wire1.endTransmission(false);
    Wire1.requestFrom(addr, len);
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire1.read();
}

void readImu() {
    uint8_t b[6];

    readRegs(ACCEL, 0x12, b, 6);
    ax = (int16_t)((b[1] << 8) | b[0]) / 32768.0f * 24.0f;     // g
    ay = (int16_t)((b[3] << 8) | b[2]) / 32768.0f * 24.0f;     // g
    az = (int16_t)((b[5] << 8) | b[4]) / 32768.0f * 24.0f;     // g

    readRegs(GYRO, 0x02, b, 6);
    gx = (int16_t)((b[1] << 8) | b[0]) / 32768.0f * 2000.0f - gyroOffsetX;   // deg/s
    gy = (int16_t)((b[3] << 8) | b[2]) / 32768.0f * 2000.0f - gyroOffsetY;   // deg/s
    gz = (int16_t)((b[5] << 8) | b[4]) / 32768.0f * 2000.0f - gyroOffsetZ;   // deg/s
}

// One Mahony step for one axis
void mahonyStep(float gyroRate, float accelAngle, float &angle, float &biasI,
                float dt, bool useAccel) {
    float rate = gyroRate + biasI;                          // gyro with learned bias
    if (useAccel) {
        float error = accelAngle - angle;                   // 1. error
        biasI += KI * error * dt;                           // 2. bias memory
        biasI = constrain(biasI, -I_LIMIT, I_LIMIT);        //    limit it
        rate = gyroRate + KP * error + biasI;               // 3. corrected rate
    }
    angle += rate * dt;                                     // 4. new angle
}

void setup() {
    Serial.begin(115200);
    while (!Serial) delay(10);   // waits until the serial monitor is open

    Wire1.setSDA(26);
    Wire1.setSCL(27);
    Wire1.begin();
    Wire1.setClock(400000);

    // Accelerometer: reset, power on, +-24 g, 100 Hz
    writeReg(ACCEL, 0x7E, 0xB6); delay(2);
    writeReg(ACCEL, 0x7C, 0x00); delay(5);
    writeReg(ACCEL, 0x7D, 0x04); delay(50);
    writeReg(ACCEL, 0x41, 0x03);
    writeReg(ACCEL, 0x40, 0xA8);

    // Gyro: reset, +-2000 deg/s, 100 Hz, normal mode
    writeReg(GYRO, 0x14, 0xB6); delay(30);
    writeReg(GYRO, 0x0F, 0x00);
    writeReg(GYRO, 0x10, 0x07);
    writeReg(GYRO, 0x11, 0x00); delay(10);

    // Gyro calibration: keep the board still
    float sumX = 0, sumY = 0, sumZ = 0;
    for (int i = 0; i < 500; i++) {
        readImu(); sumX += gx; sumY += gy; sumZ += gz; delay(2);
    }
    gyroOffsetX = sumX / 500;
    gyroOffsetY = sumY / 500;
    gyroOffsetZ = sumZ / 500;

    // Start angles from the accelerometer
    float sumPitch = 0, sumYaw = 0;
    for (int i = 0; i < 50; i++) {
        readImu();
        sumPitch += atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
        sumYaw   += atan2f( ay, az) * RAD_TO_DEG_F;
        delay(10);
    }
    pitchMahony = sumPitch / 50;
    yawMahony   = sumYaw   / 50;

    // Log header
    Serial.printf("# gyro_offsets_dps,%.4f,%.4f,%.4f\n", gyroOffsetX, gyroOffsetY, gyroOffsetZ);
    Serial.println("ax,ay,az,gx,gy,gz,dt,pitch_mahony,yaw_mahony,pitch_I,yaw_I,acc_ok");

    lastUs = micros();
}

void loop() {
    uint32_t nowUs = micros();
    if (nowUs - lastUs < 10000) return;          // run at 100 Hz
    float dt = (nowUs - lastUs) / 1000000.0f;
    lastUs = nowUs;

    readImu();

    // 1 g check: trust the accelerometer only when it sees gravity alone
    float aMag = sqrtf(ax * ax + ay * ay + az * az);
    bool accOk = fabsf(aMag - 1.0f) < ACC_TOL;

    pitchAccel = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG_F;
    yawAccel   = atan2f( ay, az) * RAD_TO_DEG_F;

    mahonyStep(gy, pitchAccel, pitchMahony, pitchI, dt, accOk);
    mahonyStep(gx, yawAccel,   yawMahony,   yawI,   dt, accOk);

    // One CSV line per loop
    Serial.printf("%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.6f,%.3f,%.3f,%.4f,%.4f,%d\n",
                  ax, ay, az, gx, gy, gz, dt,
                  pitchMahony, yawMahony, pitchI, yawI, accOk);
}

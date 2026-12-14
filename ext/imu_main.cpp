// MPU6500 (sold as MPU6050, WHO_AM_I 0x70) via the MPU9250_WE library. Output: t,ax,ay,az,gx,gy,gz (ms, m/s^2, rad/s).
// Send 'c' over serial with the board flat and still (Z up) to calibrate; offsets are kept in flash.
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <MPU6500_WE.h>

constexpr int sda_pin = 8;
constexpr int scl_pin = 9;
constexpr uint32_t period_ms = 500;
constexpr uint8_t sensor_address = 0x68;
constexpr float gravity = 9.80665f;
constexpr int calibration_samples = 1000;
constexpr float max_gyro_spread = 0.1f;  // rad/s, more means the board moved
constexpr float max_tilt_error = 3.0f;   // m/s^2, more means the board is not flat, Z up

MPU6500_WE mpu(sensor_address);
Preferences preferences;
float offsets[6] = {};  // ax, ay, az, gx, gy, gz

// The library does not report I2C errors, so check that the sensor still answers.
bool read_sensor(float (&values)[6]) {
    Wire.beginTransmission(sensor_address);
    if (Wire.endTransmission() != 0) {
        return false;
    }
    const xyzFloat a = mpu.getGValues();
    const xyzFloat g = mpu.getGyrValues();
    values[0] = a.x * gravity;
    values[1] = a.y * gravity;
    values[2] = a.z * gravity;
    values[3] = g.x * DEG_TO_RAD;
    values[4] = g.y * DEG_TO_RAD;
    values[5] = g.z * DEG_TO_RAD;
    return true;
}

void calibrate() {
    Serial.println("Calibrating, keep the board flat and still");
    float sum[6] = {};
    float low[6], high[6];
    for (int i = 0; i < calibration_samples; ++i) {
        float values[6];
        if (!read_sensor(values)) {
            Serial.println("Calibration failed: sensor read error");
            return;
        }
        for (int axis = 0; axis < 6; ++axis) {
            sum[axis] += values[axis];
            low[axis] = i ? min(low[axis], values[axis]) : values[axis];
            high[axis] = i ? max(high[axis], values[axis]) : values[axis];
        }
        delay(2);
    }

    float mean[6];
    for (int axis = 0; axis < 6; ++axis) {
        mean[axis] = sum[axis] / calibration_samples;
    }
    mean[2] -= gravity;  // keep gravity on Z

    for (int axis = 3; axis < 6; ++axis) {
        if (high[axis] - low[axis] > max_gyro_spread) {
            Serial.println("Calibration rejected: board moved");
            return;
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        if (fabsf(mean[axis]) > max_tilt_error) {
            Serial.println("Calibration rejected: board not flat with Z up");
            return;
        }
    }

    memcpy(offsets, mean, sizeof(offsets));
    const bool saved = preferences.putBytes("offsets", offsets, sizeof(offsets)) == sizeof(offsets);
    Serial.println(saved ? "Calibration saved" : "Calibrated, but saving to flash failed");
}

void setup() {
    Serial.begin(115200);
    const uint32_t start = millis();
    while (!Serial && (millis() - start < 3000)) {
        delay(10);
    }

    Wire.begin(sda_pin, scl_pin);
    while (!mpu.init()) {
        Serial.println("MPU6500 not found");
        delay(1000);
    }
    mpu.setAccRange(MPU9250_ACC_RANGE_2G);
    mpu.setGyrRange(MPU9250_GYRO_RANGE_500);
    mpu.enableGyrDLPF();
    mpu.setGyrDLPF(MPU9250_DLPF_0);
    mpu.enableAccDLPF(true);
    mpu.setAccDLPF(MPU9250_DLPF_0);

    preferences.begin("imu");
    if (preferences.getBytes("offsets", offsets, sizeof(offsets)) != sizeof(offsets)) {
        Serial.println("Not calibrated, send 'c' to calibrate");
    }
}

void loop() {
    while (Serial.available()) {
        if (Serial.read() == 'c') {
            calibrate();
        }
    }

    float v[6];
    const uint32_t timestamp = millis();
    if (read_sensor(v)) {
        for (int axis = 0; axis < 6; ++axis) {
            v[axis] -= offsets[axis];
        }
        Serial.printf("%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
                      timestamp, v[0], v[1], v[2], v[3], v[4], v[5]);
    } else {
        Serial.println("Sensor read failed");
    }

    delay(period_ms);
}

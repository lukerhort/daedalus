// bench/icm20948_bench.cpp — standalone bench test for Icm20948Driver. Bench
// tool, not flight code (mirrors bench/bmp384_bench.cpp). Runs the driver's
// two non-blocking state machines (accel+gyro, magnetometer) as fast as
// loop() spins and prints the latest accel/gyro/mag sample over serial at
// ~10 Hz.
//
// Sanity check while sitting still on a bench: accel should read roughly
// (0, 0, +/-9.8) m/s^2 on whichever axis is vertical (magnitude ~9.8 m/s^2
// total), gyro should read close to (0, 0, 0) rad/s (a few hundredths at
// most — bias, not motion), and mag magnitude should land somewhere near
// Earth's field (roughly 25-65 uT depending on location), not exactly 0
// and not pegged at a huge/clipped value.
#include <Arduino.h>
#include <Wire.h>
#include "../drivers/icm20948_driver.h"

using daedalus::ImuSample;
using daedalus::Icm20948Driver;

Icm20948Driver imu;  // default address 0x68 (AD0 low) — UNCONFIRMED by any
                      // bench scan in this repo; run i2c_scan.cpp first and
                      // pass 0x69 to the constructor if AD0 is wired high.

ImuSample latest{};        // most recent sample with accel+gyro valid == true
uint32_t  good_samples = 0;
uint32_t  last_print_ms = 0;

constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;

void setup() {
    Wire.begin();
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}  // bench tool: OK to wait for monitor

    if (imu.init()) {
        Serial.println("ICM-20948 init OK");
    } else {
        Serial.println("ICM-20948 init FAILED - check wiring / I2C address");
    }
}

void loop() {
    // read() advances both of the driver's internal state machines by one
    // step per call and never blocks; out.valid is true only on the tick a
    // fresh ACCEL+GYRO burst read just completed (mag_ut updates on its
    // own slower cadence regardless — see icm20948_driver.h), so we latch
    // it here for the slower ~10 Hz print below.
    ImuSample sample{};
    if (imu.read(sample) && sample.valid) {
        latest = sample;
        ++good_samples;
    }

    if (millis() - last_print_ms >= 100) {
        last_print_ms = millis();
        if (latest.valid) {
            Serial.printf(
                "accel(m/s^2)=[%.3f %.3f %.3f]  "
                "gyro(rad/s)=[%.4f %.4f %.4f]  gyro(deg/s)=[%.2f %.2f %.2f]  "
                "mag(uT)=[%.2f %.2f %.2f]  (fresh accel/gyro samples=%lu)\n",
                static_cast<double>(latest.accel_mps2[0]),
                static_cast<double>(latest.accel_mps2[1]),
                static_cast<double>(latest.accel_mps2[2]),
                static_cast<double>(latest.gyro_rps[0]),
                static_cast<double>(latest.gyro_rps[1]),
                static_cast<double>(latest.gyro_rps[2]),
                static_cast<double>(latest.gyro_rps[0] * kRadToDeg),
                static_cast<double>(latest.gyro_rps[1] * kRadToDeg),
                static_cast<double>(latest.gyro_rps[2] * kRadToDeg),
                static_cast<double>(latest.mag_ut[0]),
                static_cast<double>(latest.mag_ut[1]),
                static_cast<double>(latest.mag_ut[2]),
                static_cast<unsigned long>(good_samples));
        } else {
            Serial.println("no valid sample yet");
        }
    }
}

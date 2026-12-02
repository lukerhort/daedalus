// bench/bmp384_bench.cpp — standalone bench test for Bmp384Driver. Bench
// tool, not flight code (mirrors bench/i2c_scan.cpp). Runs the driver's
// non-blocking state machine as fast as loop() spins and prints the
// latest pressure/temperature over serial at ~1 Hz.
//
// Sanity check: at Denver-area elevation (~1,600-1,700 m) this should
// read roughly 82-84 kPa. If it prints ~101 kPa (sea level), the
// compensation math regressed to sea-level constants.
#include <Arduino.h>
#include <Wire.h>
#include "../drivers/bmp384_driver.h"

using daedalus::BaroSample;
using daedalus::Bmp384Driver;

Bmp384Driver baro;  // default address 0x77 — confirmed alive by i2c_scan.cpp

BaroSample latest{};       // most recent sample with valid == true
uint32_t   good_samples = 0;
uint32_t   last_print_ms = 0;

void setup() {
    Wire.begin();
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}  // bench tool: OK to wait for monitor

    if (baro.init()) {
        Serial.println("BMP384 init OK");
    } else {
        Serial.println("BMP384 init FAILED - check wiring / I2C address");
    }
}

void loop() {
    // read() advances the driver's internal state machine by one step per
    // call and never blocks; out.valid is true only on the specific call
    // where a fresh conversion just finished, so we latch it here for the
    // slower ~1 Hz print below.
    BaroSample sample{};
    if (baro.read(sample) && sample.valid) {
        latest = sample;
        ++good_samples;
    }

    if (millis() - last_print_ms >= 1000) {
        last_print_ms = millis();
        if (latest.valid) {
            Serial.printf("pressure=%.2f Pa  temperature=%.2f C  (fresh samples=%lu)\n",
                          static_cast<double>(latest.pressure_pa),
                          static_cast<double>(latest.temperature_c),
                          static_cast<unsigned long>(good_samples));
        } else {
            Serial.println("no valid sample yet");
        }
    }
}

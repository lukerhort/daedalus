// bench/neo_m9n_bench.cpp — standalone bench test for NeoM9nDriver. Bench
// tool, not flight code (mirrors bench/bmp384_bench.cpp). Runs the
// driver's non-blocking incremental UBX parser as fast as loop() spins and
// prints the held GpsSample (lat/lon/alt/sats/fix) over serial at ~1 Hz.
//
// *** WIRING ASSUMPTION: this bench tool assumes the NEO-M9N is wired
// I2C/DDC at the u-blox factory-default address 0x42, matching this
// project's other I2C sensors. See neo_m9n_driver.h's header comment for
// why this is an UNVERIFIED assumption (GPS breakouts are commonly wired
// UART instead, even in otherwise-I2C projects) — confirm the real
// wiring before trusting "init OK" / a fix on real hardware. ***
//
// Indoors, or anywhere without a clear view of the sky, expect fix=0 and
// num_sats=0 (or a low count that never turns into a fix) for as long as
// the antenna can't see enough satellites — that's the module correctly
// reporting no solution, not a driver bug. Take this test outside (or
// right up against a window) for a real fix; cold-start time-to-first-fix
// can range from ~25-30 s in open sky to several minutes with a partial
// view, per the NEO-M9N data sheet's acquisition specs.
#include <Arduino.h>
#include <Wire.h>
#include "../drivers/neo_m9n_driver.h"

using daedalus::GpsSample;
using daedalus::NeoM9nDriver;

NeoM9nDriver gps;  // default address 0x42 — UNVERIFIED wiring assumption, see neo_m9n_driver.h

GpsSample latest{};        // updated every tick: driver already holds last-good
                            // position across fix dropouts and reports the
                            // current satellite count/fix state each call
uint32_t  good_fixes = 0;  // count of ticks where a fresh good fix just landed
uint32_t  last_print_ms = 0;

void setup() {
    Wire.begin();
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}  // bench tool: OK to wait for monitor

    if (gps.init()) {
        Serial.println("NEO-M9N init OK (bus ACKed, UBX-NAV-PVT output requested on I2C)");
    } else {
        Serial.println("NEO-M9N init FAILED - no ACK at 0x42. Check wiring/address, "
                        "and consider whether this module is actually UART-wired "
                        "(see neo_m9n_driver.h header comment).");
    }
}

void loop() {
    // read() advances the driver's incremental UBX parser by one bounded
    // I2C poll per call and never blocks; the return value (== out.fix)
    // is true only on the specific call where a fresh, checksum-verified
    // NAV-PVT reporting a good fix just landed. We don't gate the latch
    // on that here (unlike bmp384_bench's baro.read()) because GpsSample
    // is always internally coherent tick-to-tick: position holds the
    // last known good fix, and num_sats/fix reflect the most recently
    // parsed message even during a fix dropout — see neo_m9n_driver.h.
    GpsSample sample{};
    if (gps.read(sample)) {
        ++good_fixes;
    }
    latest = sample;

    if (millis() - last_print_ms >= 1000) {
        last_print_ms = millis();
        Serial.printf("fix=%d  sats=%u  lat=%.7f  lon=%.7f  alt_msl=%.2f m  (good fixes so far=%lu)\n",
                      latest.fix ? 1 : 0,
                      latest.num_sats,
                      latest.lat_deg,
                      latest.lon_deg,
                      static_cast<double>(latest.alt_msl_m),
                      static_cast<unsigned long>(good_fixes));
    }
}

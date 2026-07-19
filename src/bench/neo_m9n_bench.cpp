// bench/neo_m9n_bench.cpp — standalone bench test for NeoM9nDriver. Bench
// tool, not flight code (mirrors bench/bmp384_bench.cpp). Runs the
// driver's non-blocking incremental NMEA parser as fast as loop() spins
// and prints the held GpsSample (lat/lon/alt/sats/fix) plus parser
// diagnostics over serial at ~1 Hz.
//
// Wiring: NEO-M9N wired UART on Serial2 — Teensy pin 7 (RX2, wired to
// the module's TX) and pin 8 (TX2, wired to the module's RX). Confirm
// TX/RX are actually crossed on the bench before assuming a driver bug —
// swapped TX/RX is the single most common wiring mistake and looks
// identical to "no data at all" from software alone.
//
// Baud rate: starts at the NEO-M9N's common factory-default, 9600 (see
// NeoM9nDriver::kDefaultBaudRate). If sentences_seen stays at 0 forever
// (see below) with wiring otherwise confirmed correct, the module may
// already be configured for a different rate — 38400 is another common
// u-blox default — and this needs a real bench check (try passing 38400
// to NeoM9nDriver's constructor), not a guess left unresolved.
//
// Reading the four counters below is how to tell these apart, since
// GpsSample alone (fix=false, sats=0) looks identical for all of them:
//   - sentences_seen == 0 forever: nothing is arriving at all. Suspect
//     wiring (TX/RX swapped) or baud rate before suspecting the parser.
//   - sentences_seen growing, checksum_failures also growing on most/all
//     of them: bytes are arriving but garbled — usually wrong baud rate
//     (a baud mismatch reliably produces framing garbage that still
//     occasionally frames a plausible-looking but checksum-invalid
//     sentence), or a wiring/grounding issue.
//   - sentences_seen growing, checksum_failures near zero, but
//     fix/sats never come up: this is the expected indoor case — the
//     module is talking fine, it just doesn't have a fix. Take it
//     outside or near a window.
#include <Arduino.h>
#include "../drivers/neo_m9n_driver.h"

using daedalus::GpsSample;
using daedalus::NeoM9nDriver;

NeoM9nDriver gps;  // default: Serial2, 9600 baud — see the wiring/baud notes above

GpsSample latest{};        // updated every tick: driver already holds last-good
                            // position across fix dropouts and reports the
                            // current satellite count/fix state each call
uint32_t  good_fixes = 0;  // count of ticks where a fresh good fix just landed
uint32_t  last_print_ms = 0;

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {}  // bench tool: OK to wait for monitor

    gps.init();  // always "succeeds" — UART has no ACK to probe; see neo_m9n_driver.h
    Serial.println("NEO-M9N UART opened on Serial2 @ 9600 baud. Waiting for NMEA sentences...");
}

void loop() {
    // read() advances the driver's incremental NMEA parser by one
    // bounded UART poll per call and never blocks; the return value
    // (== out.fix) is true only on the specific call where a fresh,
    // checksum-verified GGA sentence reporting a good fix just landed.
    // We don't gate the latch on that here (unlike bmp384_bench's
    // baro.read()) because GpsSample is always internally coherent
    // tick-to-tick: position holds the last known good fix, and
    // num_sats/fix reflect the most recently parsed sentence even during
    // a fix dropout — see neo_m9n_driver.h.
    GpsSample sample{};
    if (gps.read(sample)) {
        ++good_fixes;
    }
    latest = sample;

    if (millis() - last_print_ms >= 1000) {
        last_print_ms = millis();
        Serial.printf(
            "fix=%d  sats=%u  lat=%.7f  lon=%.7f  alt_msl=%.2f m  "
            "(good fixes=%lu  sentences_seen=%lu  checksum_failures=%lu)\n",
            latest.fix ? 1 : 0,
            latest.num_sats,
            latest.lat_deg,
            latest.lon_deg,
            static_cast<double>(latest.alt_msl_m),
            static_cast<unsigned long>(good_fixes),
            static_cast<unsigned long>(gps.sentences_seen()),
            static_cast<unsigned long>(gps.checksum_failures()));
    }
}

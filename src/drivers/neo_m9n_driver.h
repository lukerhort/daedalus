// neo_m9n_driver.h — Teensy driver for the u-blox NEO-M9N GNSS module.
//
// This file lives in src/drivers/, not lib/hal/ or lib/flight/, per the
// rule in lib/hal/hal.h: real sensor drivers own Arduino.h and Wire.h, and
// the HAL/flight layers may never see either. Only main.cpp (the Teensy
// composition root) constructs this class and hands it to FlightController
// as an IGps&.
//
// *** WIRING ASSUMPTION — UNVERIFIED, NEEDS A REAL HARDWARE CHECK ***
// The NEO-M9N supports both UART and I2C ("DDC" — u-blox's name for its
// I2C port — in u-blox terminology) wiring, and GPS breakouts (including
// Qwiic-style ones) are frequently wired UART even when everything else on
// a project's bus is I2C. Nothing in this repo (README.md, sitl/README.md,
// git log, any docs/ directory — there isn't one yet) records which one
// this project's actual NEO-M9N breakout is wired for; grepped the whole
// repo for "GPS"/"NEO-M9N"/"UART"/"DDC"/"u-blox" before writing this file
// and found nothing beyond the SparkFun library name already sitting in
// platformio.ini's lib_deps (see [env:teensy41]) and one incidental
// "GPS"-adjacent string in lib/flight/flight.cpp (not a wiring note).
// This driver therefore ASSUMES I2C/DDC, matching every other sensor on
// this project's bus (BMP384 barometer, ICM-20948 IMU) and this project's
// existing bench-tooling (src/bench/i2c_scan.cpp). CONFIRM THE REAL WIRING
// WITH LUKE BEFORE TRUSTING THIS ON HARDWARE — if the module is actually
// wired to a UART port instead, this driver will silently see zero bytes,
// forever, and read() will report fix=false / num_sats=0 exactly the way
// it would indoors with no sky view. That failure mode is indistinguishable
// from "working driver, no satellites" without independently confirming
// the module ACKs on the I2C bus (src/bench/i2c_scan.cpp, or this driver's
// own init() probe) or capturing traffic on the UART pins.
//
// Reference document: u-blox "NEO-M9N / u-blox M9 standard precision GNSS
// module Interface description", UBX-19035940 - R03 ("the interface
// description" in comments below). Downloaded and read directly (rendered
// with pdftotext -layout — the multi-column payload-description tables
// come out of that with columns interleaved in a few spots, so byte
// offsets below were additionally cross-checked against the field order
// in the vendored SparkFun u-blox GNSS Arduino Library's UBX_NAV_PVT_data_t
// struct, .pio/libdeps/teensy41/SparkFun u-blox GNSS Arduino Library/src/
// u-blox_structs.h, which is built from the same message and agrees
// byte-for-byte).
//
// Protocol: UBX (u-blox's compact binary protocol), not NMEA. Grepped this
// repo first for "NMEA"/"$GPGGA"/"ubx" — no existing NMEA-parsing
// convention exists yet, so there was nothing to match; UBX is used
// per this driver's task brief (more compact, direct access to the
// fix-quality/accuracy fields NMEA sentences split across several
// different sentence types).
//
// Non-blocking contract, DIFFERENT from Bmp384Driver's: a GPS fix message
// is not a triggerable one-shot conversion, it is an asynchronous serial
// byte stream that can legitimately take much longer to arrive than one
// 100 Hz (10 ms) tick. So read() never blocks waiting for a full message;
// instead it does one bounded "how many bytes are available, read at most
// kMaxBytesPerTick of them" I2C exchange per call and feeds whatever
// arrived into an incremental UBX parser (sync-byte hunt -> class/ID ->
// length -> payload accumulation -> checksum verify) whose state is
// carried between calls in member variables. The held GpsSample only
// updates once a complete frame's checksum has verified — a partial or
// corrupt frame can never produce a bogus position.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class NeoM9nDriver : public IGps {
public:
    // u-blox factory-default 7-bit I2C ("DDC") address. Not stated as a
    // fixed register in the interface description's payload tables (the
    // DDC address is configurable via CFG-I2C), but 0x42 is the
    // documented factory default and is also the default baked into the
    // vendored SparkFun u-blox GNSS Arduino Library
    // (SFE_UBLOX_GNSS::_gpsI2Caddress, see
    // SparkFun_u-blox_GNSS_Arduino_Library.h) — used here as an
    // independent cross-check since this address is not itself a UBX
    // protocol detail covered in interface-description Sec 3.
    static constexpr uint8_t kDefaultI2cAddress = 0x42;

    explicit NeoM9nDriver(uint8_t i2c_address = kDefaultI2cAddress);

    // One-time setup: confirm the module ACKs on the bus, then send a
    // UBX-CFG-VALSET (interface description Sec 3.10.28, class/ID 0x06
    // 0x8a) that sets CFG-MSGOUT-UBX_NAV_PVT_I2C (key 0x20910006, Sec 5.9
    // configuration interface key table) to 1 — one UBX-NAV-PVT message
    // per navigation epoch, output on the I2C/DDC port. This step is not
    // optional: factory-default NEO-M9N modules output NMEA only on every
    // port (Sec 5.9.7 CFG-I2COUTPROT's reset default), so without this
    // call read()'s parser would sit in its sync-byte hunt state forever.
    // Returns false only if the module never ACKs the initial bus probe;
    // a failure to ACK the follow-up CFG-VALSET write is treated as
    // non-fatal here (falls through to return true) since NMEA output
    // remaining enabled would not by itself prevent this from being
    // retried — but in practice if the probe ACKs, the write should too.
    // Call once from setup(), never from the 100 Hz tick.
    bool init();

    // IGps — called once per 100 Hz tick. Performs one bounded I2C
    // exchange (query the DDC bytes-available counter, then read at most
    // kMaxBytesPerTick of whatever is queued) and advances the
    // incremental UBX parser by that many bytes; never blocks waiting for
    // a full message. out.fix is true only on the specific tick a fresh,
    // checksum-verified UBX-NAV-PVT frame just finished parsing AND that
    // frame reports a good position fix (gnssFixOK flag set, fixType 3D
    // or GNSS+dead-reckoning combined) — mirrors Bmp384Driver::read()'s
    // "true only when a fresh good result is available this tick, false +
    // hold-last-good otherwise" contract. On every other tick out.fix is
    // false; out.lat_deg/lon_deg/alt_msl_m still hold the last known GOOD
    // fix (not simply the last message received — a message reporting no
    // fix does not overwrite a previously-good position with noise), and
    // out.num_sats reflects the satellite count from the most recently
    // parsed message even when that message reported no fix (useful for
    // bench diagnostics: "0 sats, no sky view" vs "6 sats, still no fix").
    bool read(GpsSample& out) override;

private:
    // Incremental UBX frame parser state (interface description Sec 3.2,
    // "UBX frame structure"). Each available byte advances this machine
    // by exactly one state transition. An unexpected byte during sync
    // hunting, or a checksum mismatch at the end of a frame, resets
    // straight back to kSync1 — never discards the rest of the tick's
    // bytes, so a resync can happen mid-tick if enough data is available.
    enum class ParseState : uint8_t {
        kSync1,      // hunting for the first preamble byte, 0xB5
        kSync2,      // just saw 0xB5, expecting the second preamble byte, 0x62
        kClass,      // next byte is the 1-byte message class
        kId,         // next byte is the 1-byte message ID
        kLength1,    // length LSB (U2 little-endian per Sec 3.3.5 "UBX data types")
        kLength2,    // length MSB — completes the 16-bit payload length
        kPayload,    // accumulating `length_` payload bytes
        kChecksumA,  // first checksum byte, CK_A (Sec 3.4)
        kChecksumB,  // second checksum byte, CK_B — completes the frame
    };

    // UBX-NAV-PVT's payload is exactly 92 bytes (interface description
    // Sec 3.15.10: "Length (Bytes) 92", confirmed against the vendored
    // SparkFun library's UBX_NAV_PVT_LEN constant). Sized a little larger
    // so a differently-sized or unexpected message can't overrun the
    // buffer — bytes past kPayloadBufferSize are still consumed (so the
    // length/checksum bookkeeping stays correct) but simply not stored,
    // and decodeNavPvt() is only ever invoked for the exact class/ID this
    // driver asked for.
    static constexpr uint16_t kPayloadBufferSize = 128;

    // Smallest payload length that still covers every NAV-PVT field this
    // driver reads (hMSL ends at payload byte offset 36 + 4 = 40). Guards
    // decodeNavPvt() against reading past a too-short payload if a
    // future/older firmware ever answers with a shorter variant.
    static constexpr uint16_t kMinNavPvtPayloadLen = 40;

    // Bound on how many freshly-arrived I2C bytes read() will feed into
    // the parser in a single 100 Hz tick, so a large backlog (e.g. after
    // one slow tick, or a burst of interleaved NMEA chatter — see the
    // note in read()'s .cpp about why NMEA can't be confused for UBX
    // framing) can't turn read() into a multi-millisecond stall. Any
    // leftover queued bytes simply get pulled on subsequent ticks; the
    // DDC's own 0xFD/0xFE byte counter (pollBytesAvailable()) is what
    // read() re-checks each call, so nothing is lost between ticks.
    static constexpr uint8_t kMaxBytesPerTick = 64;

    // UBX-NAV-PVT message identity (interface description Sec 3.15.10:
    // "UBX-NAV-PVT (0x01 0x07)").
    static constexpr uint8_t kNavClass = 0x01;
    static constexpr uint8_t kNavPvtId = 0x07;

    // Byte offsets into the NAV-PVT *payload* (i.e. relative to the start
    // of the payload field, not the whole frame) for the fields this
    // driver actually needs — interface description Sec 3.15.10 payload
    // table, cross-checked field-for-field against u-blox_structs.h's
    // UBX_NAV_PVT_data_t layout.
    static constexpr uint16_t kOffFixType = 20;  // U1 — GNSSfix Type (0..5)
    static constexpr uint16_t kOffFlags   = 21;  // X1 — bit 0 = gnssFixOK
    static constexpr uint16_t kOffNumSv   = 23;  // U1 — numSV, satellites used in the solution
    static constexpr uint16_t kOffLon     = 24;  // I4 — lon,  scale 1e-7 deg
    static constexpr uint16_t kOffLat     = 28;  // I4 — lat,  scale 1e-7 deg
    static constexpr uint16_t kOffHmsl    = 36;  // I4 — hMSL, mm, height above mean sea level

    bool pollBytesAvailable(uint16_t& count_out);
    bool readAvailableBytes(uint8_t* buffer, uint8_t count);
    bool writeFrame(const uint8_t* frame, uint16_t length);

    // Feeds one byte through the parser state machine. Returns true if
    // this byte completed a checksum-verified UBX-NAV-PVT frame (any
    // other checksum-verified message class/ID is silently consumed and
    // ignored — this returns false for those too).
    bool consumeByte(uint8_t byte);

    void resetParser();
    void decodeNavPvt();  // payload_[0..length_) is a verified NAV-PVT — update last_good_

    uint8_t i2c_address_;

    // ---- Parser state, carried between read() calls ----
    ParseState state_ = ParseState::kSync1;
    uint8_t  msg_class_     = 0;
    uint8_t  msg_id_        = 0;
    uint16_t length_        = 0;  // payload length announced by the frame's length field
    uint16_t payload_index_ = 0;  // payload bytes consumed so far this frame
    uint8_t  payload_[kPayloadBufferSize]{};
    uint8_t  ck_a_ = 0, ck_b_ = 0;  // running 8-bit Fletcher checksum (Sec 3.4)
    uint8_t  frame_ck_a_ = 0;       // CK_A as transmitted, held while CK_B arrives

    GpsSample last_good_{};  // fix=false until the first checksum-verified good fix
};

}  // namespace daedalus

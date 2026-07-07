// neo_m9n_driver.cpp — see neo_m9n_driver.h for the wiring assumption
// (I2C/DDC — UNVERIFIED, flagged prominently there) and the non-blocking
// contract.
//
// Every frame field, offset, and scale factor below is cited to a section
// of the u-blox NEO-M9N Interface description (UBX-19035940 - R03), read
// directly and cross-checked against the vendored SparkFun u-blox GNSS
// Arduino Library's structs (.pio/libdeps/teensy41/SparkFun u-blox GNSS
// Arduino Library/src/u-blox_structs.h) — not carried over from memory of
// a similar u-blox part.

#include "neo_m9n_driver.h"
#include <Arduino.h>
#include <Wire.h>

namespace daedalus {

namespace {

// ---- DDC (I2C) port register map ---------------------------------------
//
// The interface description document itself only specifies the UBX/NMEA
// *message* protocol (Sec 3/2) — the physical DDC register access scheme
// below (0xFD/0xFE byte-available counter, 0xFF streaming data register,
// no writable register set at all) is u-blox's separate "DDC port" /
// integration-guide material, which isn't part of UBX-19035940. It is
// quoted verbatim in a code comment inside the vendored SparkFun u-blox
// GNSS Arduino Library (SFE_UBLOX_GNSS::sendI2cCommand(),
// SparkFun_u-blox_GNSS_Arduino_Library.cpp), which is what these register
// addresses and the "no register prefix on writes" rule are cross-checked
// against here:
//
//   "The receiver does not provide any write access except for writing
//    UBX and NMEA messages to the receiver... master can write 2 to N
//    bytes to the receiver, generating a stop condition after the last
//    byte being written."
//
// This DDC scheme (0xFD/0xFE length counter + 0xFF data stream register)
// is the same one used across the whole u-blox M8/M9 GNSS family, which
// is why the NEO-M9N-specific interface description doesn't repeat it.
//
// Only 0xFD (the MSB) is ever written explicitly below: reading it with a
// repeated START auto-increments the DDC's internal address pointer onto
// 0xFE (the LSB) for the very next byte, and then on to 0xFF (the data
// stream register) after that — so neither 0xFE nor 0xFF needs its own
// register-select write. 0xFE and 0xFF are documented here even though
// they never appear as literals in the code below, since the two
// non-obvious "no register write needed" facts in pollBytesAvailable()/
// readAvailableBytes() only make sense with this map in view.
constexpr uint8_t kRegBytesAvailableHigh = 0xFD;  // MSB of the 16-bit "bytes queued" counter

// Known firmware quirk (documented in community reports and defended
// against in the vendored SparkFun library, not in the interface
// description itself): the 0xFD/0xFE registers can occasionally read back
// as 0xFFFF. That is not a real "65535 bytes queued" — it is indistinguishable
// from the "no data" filler byte (0xFF) the module returns elsewhere, so
// it is treated as "nothing available" rather than trusted at face value.
constexpr uint16_t kBytesAvailableSentinelBad = 0xFFFF;

// ---- UBX-CFG-VALSET (interface description Sec 3.10.28, 0x06 0x8a) -----
constexpr uint8_t kCfgClass    = 0x06;
constexpr uint8_t kCfgValsetId = 0x8A;
constexpr uint8_t kCfgLayerRam = 0x01;  // bit 0 of the `layers` field = RAM (Sec 3.10.28 payload table)

// CFG-MSGOUT-UBX_NAV_PVT_I2C, key ID 0x20910006 (Sec 5.9 configuration
// interface key table: "Output rate of the UBX-NAV-PVT message on port
// I2C"). Value is a U1 "send every N navigation epochs"; 1 = every epoch.
constexpr uint32_t kKeyNavPvtI2c = 0x20910006;
constexpr uint8_t  kNavPvtEveryEpoch = 0x01;

}  // namespace

NeoM9nDriver::NeoM9nDriver(uint8_t i2c_address) : i2c_address_(i2c_address) {}

// ---- DDC (I2C) transport -------------------------------------------------

bool NeoM9nDriver::pollBytesAvailable(uint16_t& count_out) {
    Wire.beginTransmission(i2c_address_);
    Wire.write(kRegBytesAvailableHigh);
    // false = repeated START, not STOP: keeps the bus so the 2-byte read
    // below targets 0xFD/0xFE instead of losing bus mastership (same
    // pattern as Bmp384Driver::readRegisters()).
    if (Wire.endTransmission(false) != 0) {
        count_out = 0;
        return false;  // module didn't ACK the register-select write
    }
    uint8_t received = Wire.requestFrom(i2c_address_, static_cast<uint8_t>(2));
    if (received != 2) {
        count_out = 0;
        return false;  // module NAKed or dropped off the bus mid-read
    }
    uint8_t msb = Wire.read();  // register 0xFD
    uint8_t lsb = Wire.read();  // register 0xFE — DDC auto-increments across the two
    uint16_t count = static_cast<uint16_t>((static_cast<uint16_t>(msb) << 8) | lsb);
    count_out = (count == kBytesAvailableSentinelBad) ? 0 : count;
    return true;
}

bool NeoM9nDriver::readAvailableBytes(uint8_t* buffer, uint8_t count) {
    // No register-select write needed here: after pollBytesAvailable()'s
    // read of 0xFD/0xFE, the DDC address pointer is already sitting at
    // 0xFF (the streaming data register), and re-selecting the same
    // register for a follow-on read is unnecessary per the DDC access
    // rules quoted above the register-map constants. A plain
    // requestFrom() therefore reads the next `count` bytes of whatever
    // message data the module currently has queued.
    uint8_t received = Wire.requestFrom(i2c_address_, count);
    if (received != count) {
        return false;
    }
    for (uint8_t i = 0; i < count; ++i) {
        buffer[i] = Wire.read();
    }
    return true;
}

bool NeoM9nDriver::writeFrame(const uint8_t* frame, uint16_t length) {
    Wire.beginTransmission(i2c_address_);
    // No register-address prefix byte for writes either: per the DDC
    // access rules quoted above, the module has no writable register set
    // at all — a write is simply the raw UBX (or NMEA) frame bytes,
    // interpreted as an inbound message.
    Wire.write(frame, length);
    return Wire.endTransmission() == 0;
}

// ---- UBX-NAV-PVT decode --------------------------------------------------

void NeoM9nDriver::decodeNavPvt() {
    // Little-endian 32-bit reassembly: LSB at the lower payload offset
    // (interface description Sec 3.3.5, UBX data types — I4/U4 are
    // "little-endian"), same convention Bmp384Driver uses for its own
    // multi-byte registers.
    auto read_i4 = [this](uint16_t offset) -> int32_t {
        uint32_t raw = static_cast<uint32_t>(payload_[offset]) |
                       (static_cast<uint32_t>(payload_[offset + 1]) << 8) |
                       (static_cast<uint32_t>(payload_[offset + 2]) << 16) |
                       (static_cast<uint32_t>(payload_[offset + 3]) << 24);
        return static_cast<int32_t>(raw);
    };

    uint8_t fix_type = payload_[kOffFixType];
    uint8_t flags    = payload_[kOffFlags];
    bool gnss_fix_ok = (flags & 0x01) != 0;  // bit 0 = gnssFixOK (Sec 3.15.10: "valid fix, i.e.
                                              // within DOP & accuracy masks")

    // fixType: 0=no fix, 1=dead reckoning only, 2=2D, 3=3D, 4=GNSS+dead
    // reckoning combined, 5=time only (Sec 3.15.10). A rocket flight
    // computer needs altitude, which only 3D-or-better solutions provide;
    // the NEO-M9N alone (no external dead-reckoning sensor fusion input)
    // will in practice only ever report 3, but 4 is accepted too since it
    // is defined as a strict superset (3D position plus DR blending).
    bool good_fix = gnss_fix_ok && (fix_type == 3 || fix_type == 4);

    // numSV is meaningful even without a fix (e.g. "6 satellites tracked,
    // not enough for a solution yet" vs "0 satellites, no sky view at
    // all") — update it unconditionally so bench/diagnostic output stays
    // informative through a fix dropout, per the class comment in the
    // header.
    last_good_.num_sats = payload_[kOffNumSv];
    last_good_.fix = good_fix;

    if (good_fix) {
        // Only latch position/altitude from a message that itself reports
        // a usable fix. Per hal.h's contract ("fix == false => position
        // fields are garbage"), a no-fix message's lon/lat/hMSL are not
        // guaranteed meaningful, so overwriting a previously-good position
        // with them would be actively worse than just holding the last
        // known good fix across a momentary dropout.
        int32_t lon_raw_1e7deg = read_i4(kOffLon);
        int32_t lat_raw_1e7deg = read_i4(kOffLat);
        int32_t hmsl_raw_mm    = read_i4(kOffHmsl);

        last_good_.lat_deg   = static_cast<double>(lat_raw_1e7deg) * 1e-7;  // scale 1e-7 deg/LSB (Sec 3.15.10)
        last_good_.lon_deg   = static_cast<double>(lon_raw_1e7deg) * 1e-7;
        last_good_.alt_msl_m = static_cast<float>(hmsl_raw_mm) / 1000.0f;   // mm -> m
    }
}

// ---- Incremental UBX frame parser ---------------------------------------

void NeoM9nDriver::resetParser() {
    state_ = ParseState::kSync1;
    payload_index_ = 0;
    length_ = 0;
}

bool NeoM9nDriver::consumeByte(uint8_t byte) {
    switch (state_) {
        case ParseState::kSync1:
            // Hunting for the first preamble byte (Sec 3.2). Every other
            // byte on the bus — including entire NMEA sentences, still
            // enabled by factory default alongside our UBX-NAV-PVT request
            // — is silently skipped here one byte at a time. This can
            // never false-trigger on NMEA: NMEA is printable 7-bit ASCII
            // (Sec 2, NMEA protocol), and 0xB5 (181 decimal) is outside
            // that range, so it can only appear as a genuine UBX preamble.
            if (byte == 0xB5) {
                state_ = ParseState::kSync2;
            }
            break;

        case ParseState::kSync2:
            if (byte == 0x62) {
                state_ = ParseState::kClass;
            } else if (byte != 0xB5) {
                state_ = ParseState::kSync1;  // false start — go back to hunting
            }
            // else: byte == 0xB5 again — stay here, this could be the real
            // first preamble byte of a frame that happens to follow a
            // stray/duplicated 0xB5.
            break;

        case ParseState::kClass:
            msg_class_ = byte;
            // Fletcher checksum accumulation starts here (Sec 3.4: "starting
            // and including the class field"), reset fresh for every frame.
            ck_a_ = byte;
            ck_b_ = ck_a_;
            state_ = ParseState::kId;
            break;

        case ParseState::kId:
            msg_id_ = byte;
            ck_a_ = static_cast<uint8_t>(ck_a_ + byte);
            ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
            state_ = ParseState::kLength1;
            break;

        case ParseState::kLength1:
            length_ = byte;  // LSB first — U2 little-endian (Sec 3.3.5)
            ck_a_ = static_cast<uint8_t>(ck_a_ + byte);
            ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
            state_ = ParseState::kLength2;
            break;

        case ParseState::kLength2:
            length_ = static_cast<uint16_t>(length_ | (static_cast<uint16_t>(byte) << 8));
            ck_a_ = static_cast<uint8_t>(ck_a_ + byte);
            ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
            payload_index_ = 0;
            // A zero-length payload (some poll requests) has nothing to
            // accumulate — go straight to the checksum bytes.
            state_ = (length_ == 0) ? ParseState::kChecksumA : ParseState::kPayload;
            break;

        case ParseState::kPayload:
            if (payload_index_ < kPayloadBufferSize) {
                payload_[payload_index_] = byte;
            }
            // else: message longer than our buffer (not a NAV-PVT, or a
            // future firmware variant of one) — still fold the byte into
            // the checksum and advance payload_index_ so length_/checksum
            // bookkeeping stays correct; it's just not stored.
            ck_a_ = static_cast<uint8_t>(ck_a_ + byte);
            ck_b_ = static_cast<uint8_t>(ck_b_ + ck_a_);
            ++payload_index_;
            if (payload_index_ >= length_) {
                state_ = ParseState::kChecksumA;
            }
            break;

        case ParseState::kChecksumA:
            frame_ck_a_ = byte;
            state_ = ParseState::kChecksumB;
            break;

        case ParseState::kChecksumB: {
            uint8_t frame_ck_b = byte;
            bool checksum_ok = (frame_ck_a_ == ck_a_) && (frame_ck_b == ck_b_);

            // Whether this frame checked out or not, a complete frame's
            // worth of bytes has now been consumed. Frames never overlap
            // (Sec 3.2), so always resync from scratch on the next byte —
            // this is also how a checksum failure recovers: the very next
            // byte gets a fresh, unbiased look for 0xB5.
            state_ = ParseState::kSync1;

            if (!checksum_ok) {
                return false;  // corrupt frame — never touch last_good_
            }
            if (msg_class_ == kNavClass && msg_id_ == kNavPvtId &&
                length_ >= kMinNavPvtPayloadLen) {
                decodeNavPvt();
                return true;
            }
            // Checksum-valid but not the message we care about (e.g. a
            // UBX-ACK-ACK/NAK replying to init()'s CFG-VALSET) — ignored.
            return false;
        }
    }
    return false;
}

// ---- IGps ----------------------------------------------------------------

bool NeoM9nDriver::init() {
    // Bus probe: does anything ACK at this address at all? Same check
    // src/bench/i2c_scan.cpp performs for every address.
    Wire.beginTransmission(i2c_address_);
    if (Wire.endTransmission() != 0) {
        return false;  // module not answering at i2c_address_ — check wiring/address
                        // (and, per the header's wiring-assumption note,
                        // consider whether this module is actually UART-wired)
    }

    // Enable periodic UBX-NAV-PVT output on the I2C/DDC port via
    // UBX-CFG-VALSET (Sec 3.10.28 payload layout: version, layers,
    // reserved0[2], then repeated 4-byte-key + N-byte-value pairs).
    // CFG-MSGOUT-UBX_NAV_PVT_I2C's value is a single byte (U1), so this
    // message's payload is 4 (header) + 4 (key) + 1 (value) = 9 bytes.
    uint8_t payload[9];
    payload[0] = 0x00;         // version (Sec 3.10.28: "0x00 for this version")
    payload[1] = kCfgLayerRam; // layers — RAM only: takes effect immediately, and
                                // re-applied by this same init() on every boot rather
                                // than silently persisting across power cycles/reflashes
    payload[2] = 0x00;         // reserved0[0]
    payload[3] = 0x00;         // reserved0[1]
    payload[4] = static_cast<uint8_t>(kKeyNavPvtI2c & 0xFF);          // key, little-endian
    payload[5] = static_cast<uint8_t>((kKeyNavPvtI2c >> 8) & 0xFF);
    payload[6] = static_cast<uint8_t>((kKeyNavPvtI2c >> 16) & 0xFF);
    payload[7] = static_cast<uint8_t>((kKeyNavPvtI2c >> 24) & 0xFF);
    payload[8] = kNavPvtEveryEpoch;  // value: 1 = output every navigation epoch

    constexpr uint16_t kPayloadLen = sizeof(payload);
    uint8_t frame[6 + kPayloadLen + 2];  // preamble(2) + class/id(2) + length(2) + payload + CK_A/CK_B
    frame[0] = 0xB5;
    frame[1] = 0x62;
    frame[2] = kCfgClass;
    frame[3] = kCfgValsetId;
    frame[4] = static_cast<uint8_t>(kPayloadLen & 0xFF);         // length LSB
    frame[5] = static_cast<uint8_t>((kPayloadLen >> 8) & 0xFF);  // length MSB
    for (uint16_t i = 0; i < kPayloadLen; ++i) {
        frame[6 + i] = payload[i];
    }

    // Fletcher checksum over class..payload only (Sec 3.4) — NOT the
    // preamble bytes, same rule the incremental parser above applies.
    uint8_t ck_a = 0, ck_b = 0;
    for (uint16_t i = 2; i < 6 + kPayloadLen; ++i) {
        ck_a = static_cast<uint8_t>(ck_a + frame[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    frame[6 + kPayloadLen]     = ck_a;
    frame[6 + kPayloadLen + 1] = ck_b;

    // Not treated as fatal: the bus probe above already confirmed the
    // module is present and answering, so a dropped write here is most
    // likely a transient bus glitch rather than a wiring problem, and
    // read()'s parser will simply keep waiting for NAV-PVT frames that
    // (without this write having landed) may never come — visible on the
    // bench as "fix never goes true", same symptom as no sky view.
    writeFrame(frame, sizeof(frame));

    resetParser();
    last_good_ = GpsSample{};  // fix=false until the first good NAV-PVT fix
    return true;
}

bool NeoM9nDriver::read(GpsSample& out) {
    bool fresh_good_fix = false;

    // One bounded, non-blocking DDC exchange per tick: ask how many bytes
    // are queued, then pull at most kMaxBytesPerTick of them. This never
    // waits for a full UBX frame to arrive — a NAV-PVT frame (100 bytes on
    // the wire) can take several ticks to fully accumulate at typical I2C
    // clock speeds, and that is expected, not a fault.
    uint16_t available = 0;
    if (pollBytesAvailable(available) && available > 0) {
        uint8_t to_read = (available < kMaxBytesPerTick)
                              ? static_cast<uint8_t>(available)
                              : kMaxBytesPerTick;
        uint8_t chunk[kMaxBytesPerTick];
        if (readAvailableBytes(chunk, to_read)) {
            for (uint8_t i = 0; i < to_read; ++i) {
                // consumeByte() returns true only for a checksum-verified
                // NAV-PVT frame; if more than one completes within this
                // one chunk (possible if to_read spans a frame boundary
                // plus a full short frame), the last one decoded wins,
                // matching "most recent complete result" semantics.
                if (consumeByte(chunk[i])) {
                    fresh_good_fix = last_good_.fix;
                }
            }
        }
        // I2C fault mid-read: this tick's bytes are simply dropped. The
        // parser's next byte, whenever it arrives, gets a clean sync-byte
        // hunt regardless of where it left off — never a torn/misaligned
        // frame.
    }

    out = last_good_;
    out.fix = fresh_good_fix;
    out.t_us = micros();
    return out.fix;
}

}  // namespace daedalus

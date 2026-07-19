// neo_m9n_driver.cpp — see neo_m9n_driver.h for the UART/NMEA rewrite
// rationale and the non-blocking contract.
//
// GGA field layout and the NMEA checksum algorithm are cited against
// gpsd's "NMEA Revealed" reference (gpsd.gitlab.io/gpsd/NMEA.html),
// cross-checked against a real u-blox ZED-F9R NMEA GGA log sample —
// both agree field-for-field. Not carried over from the old I2C/UBX
// version's citations, which no longer apply to anything in this file.

#include "neo_m9n_driver.h"
#include <Arduino.h>
#include <cstdlib>  // atoi, atof

namespace daedalus {

NeoM9nDriver::NeoM9nDriver(uint32_t baud_rate) : baud_rate_(baud_rate) {}

// ---- IGps ----------------------------------------------------------------

bool NeoM9nDriver::init() {
    Serial2.begin(baud_rate_);
    resetParser();
    last_good_ = GpsSample{};  // fix=false until the first checksum-verified good fix
    return true;  // see the header comment: UART has no ACK to probe, so this can't meaningfully fail
}

bool NeoM9nDriver::read(GpsSample& out) {
    bool fresh_good_fix = false;

    // Bounded, non-blocking UART read: pull whatever bytes are already
    // queued in Serial2's own receive buffer, up to kMaxBytesPerTick —
    // never wait for more. A full GGA sentence (at most 82 bytes on the
    // wire, NMEA 0183 spec) will typically complete over just a handful
    // of ticks even at the slowest supported baud rate; that is
    // expected, not a fault.
    for (uint8_t i = 0; i < kMaxBytesPerTick && Serial2.available() > 0; ++i) {
        char c = static_cast<char>(Serial2.read());
        if (consumeByte(c)) {
            fresh_good_fix = last_good_.fix;
        }
    }

    out = last_good_;
    out.fix = fresh_good_fix;
    out.t_us = micros();
    return out.fix;
}

// ---- Incremental NMEA sentence parser ------------------------------------

void NeoM9nDriver::resetParser() {
    state_ = ParseState::kWaitingForStart;
    sentence_len_ = 0;
    checksum_ = 0;
}

bool NeoM9nDriver::consumeByte(char c) {
    if (c == '$') {
        // Start of a new sentence — abandon whatever was in progress. A
        // dropped byte or a missing terminator could otherwise strand
        // the parser waiting for a '\n' that may never come; sentences
        // never nest, so restarting here is always correct rather than
        // just "hopeful."
        state_ = ParseState::kBody;
        sentence_len_ = 0;
        checksum_ = 0;
        return false;
    }

    switch (state_) {
        case ParseState::kWaitingForStart:
            break;  // not '$' — keep hunting, ignore the byte

        case ParseState::kBody:
            if (c == '*') {
                state_ = ParseState::kChecksumHi;
            } else {
                // NMEA checksum: 8-bit XOR of every character strictly
                // between '$' and '*' (both delimiters excluded).
                checksum_ ^= static_cast<uint8_t>(c);
                if (sentence_len_ < kMaxSentenceLen) {
                    sentence_[sentence_len_++] = c;
                }
                // else: sentence longer than our buffer (not a real GGA,
                // or an unexpected variant) — still fold into the
                // checksum so the bookkeeping stays correct, just don't
                // store past the buffer.
            }
            break;

        case ParseState::kChecksumHi: {
            int digit = hexDigitValue(c);
            if (digit < 0) {
                state_ = ParseState::kWaitingForStart;  // malformed — resync
                break;
            }
            checksum_hi_nibble_ = static_cast<uint8_t>(digit);
            state_ = ParseState::kChecksumLo;
            break;
        }

        case ParseState::kChecksumLo: {
            int digit = hexDigitValue(c);
            if (digit < 0) {
                state_ = ParseState::kWaitingForStart;  // malformed — resync
                break;
            }
            uint8_t transmitted = static_cast<uint8_t>((checksum_hi_nibble_ << 4) | digit);
            sentence_checksum_ok_ = (transmitted == checksum_);
            state_ = ParseState::kWaitingForLf;
            break;
        }

        case ParseState::kWaitingForLf:
            if (c == '\n') {
                state_ = ParseState::kWaitingForStart;
                ++sentences_seen_;
                if (!sentence_checksum_ok_) {
                    ++checksum_failures_;
                } else if (isGgaSentence()) {
                    decodeGga();
                    return true;
                }
            }
            // else: tolerate '\r' (the normal case) or anything else
            // while waiting for the terminator.
            break;
    }
    return false;
}

bool NeoM9nDriver::isGgaSentence() const {
    // sentence_[0..1] = 2-character talker ID (GP/GN/GL/GA/GB/GQ/...),
    // sentence_[2..4] = sentence type. Accept any talker ID — which one
    // a multi-constellation receiver uses depends on its constellation
    // configuration (GN for combined GNSS, GP for GPS-only, etc.), not
    // something this driver should hardcode.
    return sentence_len_ >= 5 &&
           sentence_[2] == 'G' && sentence_[3] == 'G' && sentence_[4] == 'A';
}

void NeoM9nDriver::decodeGga() {
    sentence_[sentence_len_] = '\0';  // null-terminate for string parsing (buffer sized kMaxSentenceLen+1)

    const char* fields[kMaxGgaFields];
    uint8_t field_count = splitFields(sentence_, fields, kMaxGgaFields);

    // GGA field layout (NMEA 0183 / gpsd "NMEA Revealed"): 0 = talker+type
    // tag (e.g. "GNGGA", already checked by isGgaSentence()), 1 = UTC
    // time, 2 = latitude (ddmm.mmmm), 3 = N/S, 4 = longitude
    // (dddmm.mmmm), 5 = E/W, 6 = fix quality (0 = invalid/no fix), 7 =
    // satellites used, 8 = HDOP, 9 = altitude above mean sea level
    // (meters — matches hal.h's alt_msl_m exactly), 10 = altitude units
    // ("M"), 11 = geoidal separation, 12 = separation units, 13 = DGPS
    // age, 14 = DGPS station ID.
    if (field_count < 10) {
        return;  // too short to be a genuine GGA sentence — ignore
    }

    int fix_quality = atoi(fields[6]);
    uint8_t num_sats = static_cast<uint8_t>(atoi(fields[7]));

    // numSV is meaningful even without a fix ("6 satellites tracked, not
    // enough for a solution yet" vs. "0 satellites, no sky view at
    // all") — update it unconditionally so bench/diagnostic output
    // stays informative through a fix dropout, per the class comment in
    // the header.
    last_good_.num_sats = num_sats;
    last_good_.fix = (fix_quality > 0);  // 0 = invalid, per the GGA fix-quality field

    if (last_good_.fix && fields[2][0] != '\0' && fields[4][0] != '\0') {
        // Only latch position/altitude from a sentence that itself
        // reports a usable fix, and only if the lat/lon fields are
        // actually populated (defensive: nothing should report
        // quality > 0 with empty position fields, but hal.h's contract
        // — "fix == false => position fields are garbage" — is exactly
        // what this guards). A no-fix sentence's position fields are
        // not guaranteed meaningful, so overwriting a previously-good
        // position with them would be actively worse than just holding
        // the last known good fix across a momentary dropout.
        double lat = nmeaCoordinateToDegrees(fields[2], 2);  // ddmm.mmmm, 2-digit degrees
        double lon = nmeaCoordinateToDegrees(fields[4], 3);  // dddmm.mmmm, 3-digit degrees
        if (fields[3][0] == 'S') {
            lat = -lat;
        }
        if (fields[5][0] == 'W') {
            lon = -lon;
        }

        last_good_.lat_deg = lat;
        last_good_.lon_deg = lon;
        last_good_.alt_msl_m = static_cast<float>(atof(fields[9]));
    }
}

// ---- Small parsing helpers ------------------------------------------------

int NeoM9nDriver::hexDigitValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

uint8_t NeoM9nDriver::splitFields(char* sentence, const char* fields_out[], uint8_t max_fields) {
    if (max_fields == 0) {
        return 0;
    }
    uint8_t count = 0;
    fields_out[count++] = sentence;
    for (char* p = sentence; *p != '\0' && count < max_fields; ++p) {
        if (*p == ',') {
            *p = '\0';
            fields_out[count++] = p + 1;
        }
    }
    return count;
}

double NeoM9nDriver::nmeaCoordinateToDegrees(const char* field, uint8_t degree_digits) {
    // Copies only up to the field's own null terminator, so a shorter-
    // than-expected field (which shouldn't happen for a checksum-valid
    // sentence, but isGgaSentence()/the checksum can't guarantee field
    // CONTENT is well-formed) can't read past its own end.
    char degree_buf[4] = {0, 0, 0, 0};
    uint8_t i = 0;
    for (; i < degree_digits && i < 3 && field[i] != '\0'; ++i) {
        degree_buf[i] = field[i];
    }
    double degrees = atof(degree_buf);
    double minutes = (field[i] != '\0') ? atof(field + i) : 0.0;
    return degrees + minutes / 60.0;
}

}  // namespace daedalus

// neo_m9n_driver.h — Teensy driver for the u-blox NEO-M9N GNSS module.
//
// This file lives in src/drivers/, not lib/hal/ or lib/flight/, per the
// rule in lib/hal/hal.h: real sensor drivers own Arduino.h and hardware
// serial ports, and the HAL/flight layers may never see either. Only
// main.cpp (the Teensy composition root) constructs this class and
// hands it to FlightController as an IGps&.
//
// *** REWRITE: this driver was originally written assuming I2C/DDC
// wiring (see git history) because nothing in the repo at the time
// recorded the real wiring. The project's IO Allocation spreadsheet has
// since settled this: the NEO-M9N is wired UART on Serial2 — Teensy pin
// 7 (RX2, receives the module's TX) and pin 8 (TX2, drives the module's
// RX) — deliberately chosen over I2C/Qwiic so GPS polling doesn't share
// (and rate-cap itself against) the bus the IMU and barometer are
// already on. Every I2C/DDC/UBX-specific fact from the old version
// (register map, Fletcher checksum, register bank layout) is gone; this
// is a full rewrite of the transport AND the protocol, not a patch.
//
// Protocol: NMEA 0183 (plain-text sentences), not UBX. NMEA is simpler
// to get right on the first pass and easy to eyeball on a serial
// monitor while debugging a wiring/baud problem — see the task brief
// this rewrite was scoped against. UBX remains a possible future
// enhancement if a real need for its more compact framing or richer
// fix-quality fields shows up; nothing here forecloses adding it later.
//
// GGA is the sentence this driver parses: of the standard NMEA sentence
// types, GGA is the one that carries position, altitude, fix quality,
// and satellite count all in one sentence (confirmed against gpsd's
// "NMEA Revealed" reference and cross-checked with a real u-blox
// ZED-F9R NMEA log — both agree field-for-field with the layout cited
// in decodeGga()'s comments below). Other sentence types (RMC, GSA,
// GSV, ...) are simply ignored by the parser.
//
// hal.h's GpsSample has exactly one "is this any good" flag, `fix` — not
// a separate general-communication `valid` plus a fix-specific
// `fix_valid` (a generic brief for this driver asked for that pair, but
// the actual struct in this codebase, which this driver must compile
// against, only has `fix` — see hal.h; not something this file can
// invent around without editing hal.h, which is out of scope). `fix`
// therefore does double duty: it means "a checksum-verified GGA
// sentence just arrived AND its own fix-quality field says we have a
// real fix." A GGA sentence that parses and checksums fine but reports
// fix quality 0 (no fix — the ordinary indoor case) still updates
// num_sats, just not fix or the position fields.
//
// Non-blocking contract: a full NMEA sentence can take longer to arrive
// than one 100 Hz (10 ms) tick — it's an asynchronous byte stream, not a
// triggerable one-shot conversion. read() never blocks waiting for a
// full sentence; it pulls whatever bytes are already queued in the
// UART's own receive buffer (bounded per tick) and feeds them into an
// incremental sentence parser (hunt for '$' -> accumulate body -> read
// checksum digits -> wait for the terminating '\n') whose state is
// carried between calls in member variables. The held GpsSample only
// updates once a complete sentence's checksum has verified — a partial
// or corrupt sentence can never produce a bogus position.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class NeoM9nDriver : public IGps {
public:
    // NEO-M9N common out-of-factory default UART baud rate. If bench
    // testing at this rate produces only noise (or nothing) on Serial2,
    // the module may already be configured for a different rate (38400
    // is another common u-blox default) — this needs a real bench check
    // with a logic analyzer or by trying the alternate rate, not a guess
    // baked in here and left; see neo_m9n_bench.cpp's header comment.
    static constexpr uint32_t kDefaultBaudRate = 9600;

    explicit NeoM9nDriver(uint32_t baud_rate = kDefaultBaudRate);

    // One-time setup: opens Serial2 at baud_rate_ and resets the parser.
    // UART is a fire-and-forget transport with no bus-level ACK/NAK the
    // way I2C has, so unlike the old I2C version's init(), there is no
    // way to synchronously confirm the module is actually there and
    // wired correctly at this point — Serial2.begin() cannot itself fail
    // in any way this driver can detect. This always returns true; the
    // real liveness check is whether read() ever starts producing
    // checksum-verified sentences, which is exactly what
    // neo_m9n_bench.cpp reports on. Call once from setup(), never from
    // the 100 Hz tick.
    bool init();

    // IGps — called once per 100 Hz tick. Performs one bounded,
    // non-blocking UART read (whatever bytes are already queued, up to
    // kMaxBytesPerTick) and advances the incremental NMEA sentence
    // parser by that many bytes; never blocks waiting for a full
    // sentence. out.fix is true only on the specific tick a fresh,
    // checksum-verified GGA sentence just finished parsing AND that
    // sentence's own fix-quality field reports an actual fix (quality >
    // 0) — mirrors the rest of this project's "true only when a fresh
    // good result is available this tick, false + hold-last-good
    // otherwise" convention (see Bmp384Driver::read()). On every other
    // tick out.fix is false; out.lat_deg/lon_deg/alt_msl_m still hold
    // the last known GOOD fix (a no-fix sentence does not overwrite a
    // previously-good position with garbage), and out.num_sats reflects
    // the satellite count from the most recently parsed GGA sentence
    // even when that sentence reported no fix (useful for bench
    // diagnostics: "0 sats, no sky view" vs. "6 sats, still no fix").
    bool read(GpsSample& out) override;

    // Bench/diagnostic counters, not part of IGps — this is exactly what
    // lets a bench test distinguish "receiving well-framed NMEA data
    // that just happens to have no fix yet" from "total silence" or
    // "receiving garbage" while wired indoors with no sky view, none of
    // which a caller can tell apart from GpsSample alone (all three look
    // like fix=false, num_sats=0 forever). See neo_m9n_bench.cpp.
    uint32_t sentences_seen() const { return sentences_seen_; }       // any '$'..CRLF sentence, checksum pass or fail
    uint32_t checksum_failures() const { return checksum_failures_; }  // subset of the above that failed

private:
    // Incremental NMEA sentence parser state. Each available byte
    // advances this machine by exactly one state transition. Seeing '$'
    // in ANY state immediately (re)starts a fresh sentence — a dropped
    // byte or missing terminator could otherwise strand the parser
    // waiting on a '\n' that may never come; starting over on the next
    // '$' is always safe since sentences never nest (see consumeByte()).
    enum class ParseState : uint8_t {
        kWaitingForStart,  // hunting for '$', the start of a sentence
        kBody,             // accumulating body characters; watching for '*'
        kChecksumHi,       // first transmitted checksum hex digit
        kChecksumLo,       // second transmitted checksum hex digit
        kWaitingForLf,     // checksum digits seen — discarding until '\n'
    };

    // Maximum NMEA sentence length including '$' and the CRLF terminator
    // is 82 bytes per the NMEA 0183 spec (gpsd's "NMEA Revealed"
    // reference; also matches u-blox's own NMEA implementation). This
    // buffer holds the sentence BODY only (after '$', before '*'), sized
    // with margin for high-precision field variants some modern
    // receivers emit slightly beyond the classic 82-byte figure.
    static constexpr uint8_t kMaxSentenceLen = 96;

    // GGA has 15 comma-separated fields (index 0 = "GNGGA"/"GPGGA"/etc,
    // 1..14 = data fields) — see decodeGga()'s field-index comments.
    static constexpr uint8_t kMaxGgaFields = 16;

    // Bound on how many freshly-arrived UART bytes read() will feed into
    // the parser in a single 100 Hz tick. An NMEA sentence is at most 82
    // bytes, so this comfortably covers even a full sentence arriving in
    // one tick (e.g. after one slow tick let a backlog build up) while
    // still keeping read() itself bounded and fast.
    static constexpr uint8_t kMaxBytesPerTick = 96;

    // Feeds one byte through the parser state machine. Returns true if
    // this byte completed a checksum-verified GGA sentence (any other
    // checksum-verified sentence type, e.g. RMC/GSA/GSV, is silently
    // parsed-and-ignored — this returns false for those too, and for any
    // checksum failure).
    bool consumeByte(char c);

    void resetParser();

    // sentence_[0..sentence_len_) is a checksum-verified sentence body
    // whose first 5 characters are "??GGA" — decode its fields into
    // last_good_.
    void decodeGga();

    // True if sentence_[0..sentence_len_) starts with a 2-character
    // talker ID (GP/GN/GL/GA/GB/GQ/...) followed by "GGA" — accepting any
    // talker ID rather than hardcoding e.g. "GN" because which talker ID
    // a multi-constellation receiver uses depends on its constellation
    // configuration, not something this driver should assume.
    bool isGgaSentence() const;

    // Returns 0-15 for a valid hex digit (either case), -1 otherwise —
    // used to decode the two transmitted checksum characters.
    static int hexDigitValue(char c);

    // Splits a null-terminated, comma-separated string in place (each
    // ',' is overwritten with '\0') and fills `fields_out` with a
    // pointer to the start of each resulting field. Returns the number
    // of fields found, capped at `max_fields`. Field 0 is whatever
    // precedes the first comma (for a GGA sentence, the talker+type tag,
    // e.g. "GNGGA").
    static uint8_t splitFields(char* sentence, const char* fields_out[], uint8_t max_fields);

    // Converts an NMEA ddmm.mmmm / dddmm.mmmm coordinate field into
    // decimal degrees, unsigned (the caller applies the N/S or E/W
    // sign). `degree_digits` is 2 for latitude, 3 for longitude
    // (longitude needs a third digit since it ranges up to 180).
    static double nmeaCoordinateToDegrees(const char* field, uint8_t degree_digits);

    uint32_t baud_rate_;

    // ---- Parser state, carried between read() calls ----
    ParseState state_ = ParseState::kWaitingForStart;
    char    sentence_[kMaxSentenceLen + 1]{};  // +1 for a null terminator, added in decodeGga()
    uint8_t sentence_len_ = 0;
    uint8_t checksum_ = 0;              // running XOR over the sentence body seen so far
    uint8_t checksum_hi_nibble_ = 0;     // first transmitted checksum hex digit, held while the second arrives
    bool    sentence_checksum_ok_ = false;

    // ---- Bench/diagnostic counters (see sentences_seen()/checksum_failures() above) ----
    uint32_t sentences_seen_ = 0;
    uint32_t checksum_failures_ = 0;

    GpsSample last_good_{};  // fix=false until the first checksum-verified good fix
};

}  // namespace daedalus

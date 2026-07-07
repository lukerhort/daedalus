// bmp384_driver.cpp — see bmp384_driver.h for the non-blocking contract.
//
// Every register address, bit position, and formula step below is cited
// to a section of the Bosch BMP384 datasheet (BST-BMP384-DS003-11,
// Revision_1.0_112020), read directly rather than carried over from the
// similar-sounding BMP388/BMP390 parts.

#include "bmp384_driver.h"
#include <Arduino.h>
#include <Wire.h>
#include <cmath>  // ldexpf — exact "value * 2^exponent", used for trim scaling

namespace daedalus {

namespace {

// ---- Register map (datasheet Sec. 4, Table 24) -------------------------

constexpr uint8_t kRegChipId    = 0x00;  // Sec. 4.3.1
constexpr uint8_t kRegStatus    = 0x03;  // Sec. 4.3.3 — drdy_press / drdy_temp
constexpr uint8_t kRegData0     = 0x04;  // Sec. 4.3.4/4.3.5 — press_xlsb, burst-read start
constexpr uint8_t kRegPwrCtrl   = 0x1B;  // Sec. 4.3.16 — press_en, temp_en, mode
constexpr uint8_t kRegOsr       = 0x1C;  // Sec. 4.3.17 — oversampling
constexpr uint8_t kRegCmd       = 0x7E;  // Sec. 4.3.22 — command register
constexpr uint8_t kRegTrimStart = 0x31;  // Sec. 3.11.1, Table 23 — NVM_PAR_T1 LSB

// 21 contiguous NVM (non-volatile memory) bytes hold every trim
// coefficient: T1,T2 (2B each) + T3 (1B) + P1,P2 (2B each) + P3,P4 (1B
// each) + P5,P6 (2B each) + P7,P8 (1B each) + P9 (2B) + P10,P11 (1B each)
// = 2+2+1+2+2+1+1+2+2+1+1+2+1+1 = 21 bytes, addresses 0x31..0x45.
constexpr uint8_t kTrimLength = 21;

constexpr uint8_t kChipIdExpected = 0x50;  // Table 24 reset value of CHIP_ID

// STATUS (0x03) bit positions, Sec. 4.3.3.
constexpr uint8_t kStatusDrdyPressBit = 5;
constexpr uint8_t kStatusDrdyTempBit  = 6;

// PWR_CTRL (0x1B) bit layout, Sec. 4.3.16, Table 40.
constexpr uint8_t kPwrCtrlPressEn   = 1u << 0;  // Bit 0: press_en
constexpr uint8_t kPwrCtrlTempEn    = 1u << 1;  // Bit 1: temp_en
constexpr uint8_t kPwrCtrlModeShift = 4;        // Bits 5..4: mode
constexpr uint8_t kModeForced       = 0b01;     // "01" or "10" both mean forced mode

// OSR (0x1C) bit layout, Sec. 4.3.17, Table 41. osr_p occupies bits 2..0,
// osr_t occupies bits 5..3; both use the same x1..x32 encoding
// (000=x1, 001=x2, 010=x4, 011=x8, 100=x16, 101=x32).
constexpr uint8_t kOsrShiftPress = 0;
constexpr uint8_t kOsrShiftTemp  = 3;
constexpr uint8_t kOsrX8  = 0b011;  // x8 pressure oversampling
constexpr uint8_t kOsrX1  = 0b000;  // x1 temperature oversampling
// This is the datasheet's own "Drone" recommended setting (Sec. 3.5,
// Table 10: osrs_p=x8, osrs_t=x1) — good pressure resolution (~11 cm RMS
// noise) without the extra conversion time of higher oversampling, which
// matters here because we poll for completion instead of free-running.

constexpr uint8_t kCmdSoftReset = 0xB6;  // Sec. 4.3.22, Table 46

}  // namespace

Bmp384Driver::Bmp384Driver(uint8_t i2c_address) : i2c_address_(i2c_address) {}

bool Bmp384Driver::writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(i2c_address_);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;  // 0 = the slave ACKed (see i2c_scan.cpp)
}

bool Bmp384Driver::readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length) {
    Wire.beginTransmission(i2c_address_);
    Wire.write(reg);
    // false = repeated START, not STOP: keeps the bus so the read below
    // targets the register we just addressed instead of losing bus mastership.
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    uint8_t received = Wire.requestFrom(i2c_address_, length);
    if (received != length) {
        return false;  // sensor NAKed or dropped off the bus mid-read
    }
    for (uint8_t i = 0; i < length; ++i) {
        buffer[i] = Wire.read();
    }
    return true;
}

// ---- Sec. 9.1: NVM trim coefficient scaling -----------------------------
//
// The sensor stores its per-unit calibration as fixed-point integers;
// Sec. 9.1 of the datasheet gives the exact power-of-two divisor that
// turns each one into the floating-point value the Sec. 9.2/9.3 formulas
// expect. ldexpf(x, e) computes x * 2^e exactly (no rounding beyond the
// float itself), so each line below is a direct transcription of one
// datasheet equation.
void Bmp384Driver::convertTrim(const uint8_t raw_bytes[21]) {
    // Reassemble the raw NVM bytes into signed/unsigned integers per the
    // byte layout in Table 23 (LSB at the lower address, i.e. little-endian).
    RawTrim raw;
    raw.par_t1 = static_cast<uint16_t>(raw_bytes[0] | (raw_bytes[1] << 8));
    raw.par_t2 = static_cast<uint16_t>(raw_bytes[2] | (raw_bytes[3] << 8));
    raw.par_t3 = static_cast<int8_t>(raw_bytes[4]);
    raw.par_p1 = static_cast<int16_t>(raw_bytes[5] | (raw_bytes[6] << 8));
    raw.par_p2 = static_cast<int16_t>(raw_bytes[7] | (raw_bytes[8] << 8));
    raw.par_p3 = static_cast<int8_t>(raw_bytes[9]);
    raw.par_p4 = static_cast<int8_t>(raw_bytes[10]);
    raw.par_p5 = static_cast<uint16_t>(raw_bytes[11] | (raw_bytes[12] << 8));
    raw.par_p6 = static_cast<uint16_t>(raw_bytes[13] | (raw_bytes[14] << 8));
    raw.par_p7 = static_cast<int8_t>(raw_bytes[15]);
    raw.par_p8 = static_cast<int8_t>(raw_bytes[16]);
    raw.par_p9 = static_cast<int16_t>(raw_bytes[17] | (raw_bytes[18] << 8));
    raw.par_p10 = static_cast<int8_t>(raw_bytes[19]);
    raw.par_p11 = static_cast<int8_t>(raw_bytes[20]);

    // Sec. 9.1 scaling — divisor written as the ldexpf exponent (dividing
    // by 2^n is the same as ldexpf(x, -n); the datasheet's "2^-8" divisor
    // for PAR_T1 is therefore ldexpf(x, +8)).
    trim_.par_t1 = ldexpf(static_cast<float>(raw.par_t1), 8);    // / 2^-8
    trim_.par_t2 = ldexpf(static_cast<float>(raw.par_t2), -30);  // / 2^30
    trim_.par_t3 = ldexpf(static_cast<float>(raw.par_t3), -48);  // / 2^48

    trim_.par_p1 = ldexpf(static_cast<float>(raw.par_p1) - 16384.0f, -20);  // (x - 2^14) / 2^20
    trim_.par_p2 = ldexpf(static_cast<float>(raw.par_p2) - 16384.0f, -29);  // (x - 2^14) / 2^29
    trim_.par_p3 = ldexpf(static_cast<float>(raw.par_p3), -32);   // / 2^32
    trim_.par_p4 = ldexpf(static_cast<float>(raw.par_p4), -37);   // / 2^37
    trim_.par_p5 = ldexpf(static_cast<float>(raw.par_p5), 3);     // / 2^-3
    trim_.par_p6 = ldexpf(static_cast<float>(raw.par_p6), -6);    // / 2^6
    trim_.par_p7 = ldexpf(static_cast<float>(raw.par_p7), -8);    // / 2^8
    trim_.par_p8 = ldexpf(static_cast<float>(raw.par_p8), -15);   // / 2^15
    trim_.par_p9 = ldexpf(static_cast<float>(raw.par_p9), -48);   // / 2^48
    trim_.par_p10 = ldexpf(static_cast<float>(raw.par_p10), -48); // / 2^48
    trim_.par_p11 = ldexpf(static_cast<float>(raw.par_p11), -65); // / 2^65
}

// ---- Sec. 9.2: temperature compensation --------------------------------
// Must run before compensatePressure(): the pressure formula consumes
// t_lin_, the compensated-temperature carry-over the datasheet calls
// "t_lin" (Sec. 9, appendix preamble).
float Bmp384Driver::compensateTemperature(uint32_t raw_temp) {
    float partial_data1 = static_cast<float>(raw_temp) - trim_.par_t1;
    float partial_data2 = partial_data1 * trim_.par_t2;
    // t_lin = partial_data2 + partial_data1^2 * par_t3 (datasheet Sec. 9.2 verbatim)
    t_lin_ = partial_data2 + (partial_data1 * partial_data1) * trim_.par_t3;
    return t_lin_;  // degrees Celsius
}

// ---- Sec. 9.3: pressure compensation -----------------------------------
// Transcribed term-for-term from the datasheet's reference implementation;
// variable names match Sec. 9.3 so it can be checked line-by-line against
// the PDF. Depends on t_lin_ already being current — see compensateTemperature().
float Bmp384Driver::compensatePressure(uint32_t raw_press) {
    const float p = static_cast<float>(raw_press);

    // Temperature-only terms (no raw pressure): quadratic/cubic offset in t_lin.
    float partial_data1 = trim_.par_p6 * t_lin_;
    float partial_data2 = trim_.par_p7 * (t_lin_ * t_lin_);
    float partial_data3 = trim_.par_p8 * (t_lin_ * t_lin_ * t_lin_);
    float partial_out1 = trim_.par_p5 + partial_data1 + partial_data2 + partial_data3;

    // Linear-in-pressure term, with a temperature-dependent gain.
    partial_data1 = trim_.par_p2 * t_lin_;
    partial_data2 = trim_.par_p3 * (t_lin_ * t_lin_);
    partial_data3 = trim_.par_p4 * (t_lin_ * t_lin_ * t_lin_);
    float partial_out2 = p * (trim_.par_p1 + partial_data1 + partial_data2 + partial_data3);

    // Quadratic- and cubic-in-pressure correction terms.
    partial_data1 = p * p;
    partial_data2 = trim_.par_p9 + trim_.par_p10 * t_lin_;
    float partial_data3b = partial_data1 * partial_data2;
    float partial_data4 = partial_data3b + (p * p * p) * trim_.par_p11;

    return partial_out1 + partial_out2 + partial_data4;  // Pascals
}

bool Bmp384Driver::triggerMeasurement() {
    // Sec. 4.3.16: writing mode=forced (with press_en/temp_en set) starts
    // exactly one conversion; the sensor returns to sleep when it's done.
    // Forced mode must be re-selected for every single measurement
    // (Sec. 3.3.2) — there is no "keep converting" bit to leave set.
    uint8_t pwr_ctrl = static_cast<uint8_t>((kModeForced << kPwrCtrlModeShift) |
                                             kPwrCtrlTempEn | kPwrCtrlPressEn);
    return writeRegister(kRegPwrCtrl, pwr_ctrl);
}

bool Bmp384Driver::isDataReady(bool& ready_out) {
    uint8_t status = 0;
    if (!readRegisters(kRegStatus, &status, 1)) {
        ready_out = false;
        return false;  // I2C fault — caller treats this as "not ready"
    }
    // Sec. 4.3.3: both flags go high once the forced-mode conversion has
    // finished and its results are sitting in the DATA registers.
    bool drdy_press = (status >> kStatusDrdyPressBit) & 0x01;
    bool drdy_temp  = (status >> kStatusDrdyTempBit) & 0x01;
    ready_out = drdy_press && drdy_temp;
    return true;
}

bool Bmp384Driver::finishConversion(BaroSample& sample_out) {
    uint8_t raw[6];
    // Sec. 3.10: burst-read press_xlsb..temp_msb in one transaction so the
    // pressure and temperature words can't be torn across two conversions.
    if (!readRegisters(kRegData0, raw, sizeof(raw))) {
        return false;
    }

    // Each measurement is a 24-bit unsigned ADC (Analog-to-Digital
    // Converter) count, LSB (Least Significant Bit) first (Sec. 4.3.4/4.3.5).
    uint32_t raw_press = static_cast<uint32_t>(raw[0]) |
                         (static_cast<uint32_t>(raw[1]) << 8) |
                         (static_cast<uint32_t>(raw[2]) << 16);
    uint32_t raw_temp = static_cast<uint32_t>(raw[3]) |
                        (static_cast<uint32_t>(raw[4]) << 8) |
                        (static_cast<uint32_t>(raw[5]) << 16);

    // Temperature first: the pressure formula reads t_lin_ internally.
    float temperature_c = compensateTemperature(raw_temp);
    float pressure_pa = compensatePressure(raw_press);

    sample_out.temperature_c = temperature_c;
    sample_out.pressure_pa = pressure_pa;
    sample_out.valid = true;
    return true;
}

bool Bmp384Driver::init() {
    uint8_t chip_id = 0;
    if (!readRegisters(kRegChipId, &chip_id, 1)) {
        return false;  // sensor not answering at i2c_address_
    }
    if (chip_id != kChipIdExpected) {
        return false;  // wrong device at this address, or bad wiring
    }

    // Soft reset for a known register state (Sec. 4.3.22 / Table 46).
    // init() runs once at boot, before the 100 Hz loop starts, so a short
    // blocking settle time here does not violate the non-blocking
    // requirement on read() — the datasheet's electrical characteristics
    // table (Sec. 3.2) specifies a ~2 ms start-up time before registers
    // (including the NVM trim shadow registers) are trustworthy again.
    if (!writeRegister(kRegCmd, kCmdSoftReset)) {
        return false;
    }
    delay(2);

    uint8_t raw_trim[kTrimLength];
    if (!readRegisters(kRegTrimStart, raw_trim, kTrimLength)) {
        return false;
    }
    convertTrim(raw_trim);  // read from NVM once; never re-read per tick

    uint8_t osr = static_cast<uint8_t>((kOsrX1 << kOsrShiftTemp) | (kOsrX8 << kOsrShiftPress));
    if (!writeRegister(kRegOsr, osr)) {
        return false;
    }

    state_ = State::kIdle;
    last_good_ = BaroSample{};  // valid=false until the first good conversion
    return true;
}

bool Bmp384Driver::read(BaroSample& out) {
    // The return value always mirrors out.valid: true only on the tick a
    // fresh conversion was just compensated. I2C faults never surface as a
    // distinct return code — they just stall the state machine in place
    // (see triggerMeasurement()/isDataReady() call sites below), which
    // read() reports the same way as "still waiting": not-yet-valid.
    switch (state_) {
        case State::kIdle: {
            if (triggerMeasurement()) {
                state_ = State::kMeasurementTriggered;
            }
            // On I2C failure, stay in kIdle and retry the trigger next tick.
            break;
        }

        case State::kMeasurementTriggered: {
            // One tick of headroom before the first drdy poll — the
            // shortest BMP384 conversion (Sec. 3.9.1) is several
            // milliseconds, so polling on the very next tick would just
            // waste an I2C transaction.
            state_ = State::kWaitingForData;
            break;
        }

        case State::kWaitingForData: {
            bool ready = false;
            if (isDataReady(ready) && ready) {
                state_ = State::kDataReady;
            }
            // Not ready, or an I2C fault: stay here and retry next tick.
            break;
        }

        case State::kDataReady: {
            bool ok = finishConversion(last_good_);
            // Whether this succeeded or not, go back to idle so the next
            // tick starts a fresh measurement rather than retrying a
            // burst-read that already failed once.
            state_ = State::kIdle;
            out = last_good_;
            out.valid = ok;
            out.t_us = micros();
            return out.valid;
        }
    }

    // Every state above except kDataReady falls through to here: no fresh
    // sample this tick. Per the fault-tolerance contract, hold the last
    // known good pressure/temperature values but flag them not-fresh.
    out = last_good_;
    out.valid = false;
    out.t_us = micros();
    return out.valid;  // always false on this path
}

}  // namespace daedalus

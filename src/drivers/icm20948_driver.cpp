// icm20948_driver.cpp — see icm20948_driver.h for the two-die, four-bank,
// two-state-machine, non-blocking contract this driver implements.
//
// Every register address, bit position, and formula step below is cited to
// a section of one of two datasheets, both read directly (via
// `pdftotext -layout` on the downloaded PDFs) rather than carried over from
// memory of similar-sounding InvenSense parts (e.g. MPU-9250):
//   - ICM-20948 core (accel + gyro, register banks): TDK InvenSense
//     document DS-000189, Revision 1.3. Cited below as "ICM Sec. X".
//   - AK09916 magnetometer die: Asahi Kasei Microdevices document
//     015007392-E-02, 2015/12. Cited below as "AK09916 Sec. X".

#include "icm20948_driver.h"
#include <Arduino.h>
#include <Wire.h>

namespace daedalus {

namespace {

// ---- ICM-20948 register map, bank-qualified (ICM Sec. 7-11) ------------
// Register addresses REPEAT across the four banks — e.g. address 0x00 is
// WHO_AM_I in Bank 0 but GYRO_SMPLRT_DIV in Bank 2 — so every constant
// below is meaningless without the bank constant next to it.

constexpr uint8_t kBank0 = 0;
constexpr uint8_t kBank2 = 2;

// Bank 0 (ICM Sec. 7.1 register map / Sec. 8 register descriptions).
constexpr uint8_t kRegWhoAmI     = 0x00;  // Sec. 8.1
constexpr uint8_t kRegUserCtrl   = 0x03;  // Sec. 8.2
constexpr uint8_t kRegPwrMgmt1   = 0x06;  // Sec. 8.4
constexpr uint8_t kRegPwrMgmt2   = 0x07;  // Sec. 8.5
constexpr uint8_t kRegIntPinCfg  = 0x0F;  // Sec. 8.6
constexpr uint8_t kRegIntStatus1 = 0x1A;  // Sec. 8.13
constexpr uint8_t kRegAccelXoutH = 0x2D;  // Sec. 8.18 — burst-read start for accel+gyro
// REG_BANK_SEL lives at 0x7F in EVERY bank (Type "ALL", ICM Sec. 8.65) —
// it's the one address that means the same thing no matter what bank
// we're currently in, which is exactly what makes it possible to change
// banks at all.
constexpr uint8_t kRegRegBankSel = 0x7F;

constexpr uint8_t kWhoAmIExpected = 0xEA;  // ICM Sec. 8.1: fixed WHO_AM_I value

// Bank 2 (ICM Sec. 7.3 / Sec. 10) — full-scale range, DLPF (Digital
// Low-Pass Filter), ODR (Output Data Rate) configuration.
constexpr uint8_t kRegGyroSmplrtDiv    = 0x00;  // Sec. 10.1
constexpr uint8_t kRegGyroConfig1     = 0x01;  // Sec. 10.2
constexpr uint8_t kRegAccelSmplrtDiv1 = 0x10;  // Sec. 10.11 — divider bits [11:8]
constexpr uint8_t kRegAccelSmplrtDiv2 = 0x11;  // Sec. 10.12 — divider bits [7:0]
constexpr uint8_t kRegAccelConfig     = 0x14;  // Sec. 10.15

// USER_CTRL (Sec. 8.2) bit 5: I2C_MST_EN. Must be 0 for INT_PIN_CFG's
// BYPASS_EN to take effect (Sec. 8.6).
constexpr uint8_t kUserCtrlI2cMstDisabled = 0x00;

// PWR_MGMT_1 (Sec. 8.4) bit 7: DEVICE_RESET (write 1 to soft-reset).
constexpr uint8_t kPwrMgmt1DeviceReset = 1u << 7;
// PWR_MGMT_1 bits 2:0 CLKSEL — "1-5: Auto selects PLL (Phase-Locked Loop)
// if ready, else Internal oscillator"; the datasheet requires CLKSEL in
// 1..5 "to achieve full gyroscope performance". Writing this value also
// clears bit 6 SLEEP (reset default has SLEEP=1 — Sec. 8.4 reset value
// 0x41 — so this same write wakes the device).
constexpr uint8_t kPwrMgmt1WakeClkselAuto = 0x01;

// PWR_MGMT_2 (Sec. 8.5): bits 5:3 DISABLE_ACCEL, bits 2:0 DISABLE_GYRO;
// 0x00 = all six axes on.
constexpr uint8_t kPwrMgmt2AllSensorsOn = 0x00;

// INT_PIN_CFG (Sec. 8.6) bit 1: BYPASS_EN. "When asserted, the I2C_MASTER
// interface pins (ES_CL/ES_DA, the AK09916's private bus) will go into
// 'bypass mode' when the I2C master interface is disabled" — i.e. once
// I2C_MST_EN (USER_CTRL bit 5) is 0, setting this bit shorts the AK09916
// onto our own main SDA/SCL pins as an ordinary second device address.
constexpr uint8_t kIntPinCfgBypassEn = 1u << 1;

// INT_STATUS_1 (Sec. 8.13) bit 0: RAW_DATA_0_RDY_INT — "Sensor Register
// Raw Data, from all sensors, is updated and ready to be read."
constexpr uint8_t kIntStatus1RawDataRdy = 1u << 0;

// REG_BANK_SEL (Sec. 8.65) bits 5:4: USER_BANK[1:0], values 0-3.
constexpr uint8_t kRegBankSelShift = 4;

// GYRO_CONFIG_1 (Sec. 10.2) bit layout: [5:3]=GYRO_DLPFCFG, [2:1]=GYRO_FS_SEL,
// [0]=GYRO_FCHOICE (1 = DLPF enabled, filtered by GYRO_DLPFCFG).
constexpr uint8_t kGyroFchoiceEnableDlpf = 1u << 0;
constexpr uint8_t kGyroFsSelShift       = 1;
constexpr uint8_t kGyroDlpfCfgShift     = 3;
// FS_SEL=11 -> +/-2000 dps (degrees per second), the WIDEST range offered
// (Sec. 10.2 table: 00=250, 01=500, 10=1000, 11=2000 dps). Chosen instead
// of a narrower/more-sensitive range because a tumbling or spin-stabilized
// airframe during a rocket flight can easily exceed the lower ranges and
// clip/saturate the ADC (Analog-to-Digital Converter) — same "avoid
// clipping during a violent flight regime" reasoning as the accel FS
// choice below.
constexpr uint8_t kGyroFs2000dps = 0b11;
// DLPFCFG=3 -> 51.2 Hz 3dB bandwidth / 35.9 Hz NBW (Noise BandWidth) (Sec.
// 10.2, Table 16) — comfortably covers boost/burnout/staging transients
// (tens of milliseconds) while cutting high-frequency vibration noise from
// the motor and airframe.
constexpr uint8_t kGyroDlpfCfg3 = 0b011;

// ACCEL_CONFIG (Sec. 10.15) — identical bit shape to GYRO_CONFIG_1:
// [5:3]=ACCEL_DLPFCFG, [2:1]=ACCEL_FS_SEL, [0]=ACCEL_FCHOICE.
constexpr uint8_t kAccelFchoiceEnableDlpf = 1u << 0;
constexpr uint8_t kAccelFsSelShift        = 1;
constexpr uint8_t kAccelDlpfCfgShift      = 3;
// FS_SEL=11 -> +/-16g, the WIDEST range offered (Sec. 10.15 table: 00=2g,
// 01=4g, 10=8g, 11=16g). Model/high-power rocket motors routinely produce
// double-digit-g boost accelerations; the default (and most sensitive)
// +/-2g range would clip almost immediately at motor ignition, which is
// exactly the moment this flight computer most needs a usable reading.
// Trading resolution for headroom here mirrors how the BMP384 driver
// picked its own datasheet-recommended oversampling preset for its use
// case instead of just taking the power-on default.
constexpr uint8_t kAccelFs16g = 0b11;
// DLPFCFG=3 -> 50.4 Hz 3dB bandwidth / 68.8 Hz NBW (Sec. 10.15, Table 18) —
// same reasoning as the gyro DLPF choice above.
constexpr uint8_t kAccelDlpfCfg3 = 0b011;

// Sensitivity divisors for the FS ranges selected above (ICM Sec. 3.1
// Gyroscope Specifications / Sec. 3.2 Accelerometer Specifications —
// standard InvenSense sensitivity tables: 2048 LSB (Least Significant Bit)
// per g at +/-16g, 16.4 LSB per dps at +/-2000 dps).
constexpr float kAccelLsbPerG  = 2048.0f;
constexpr float kGyroLsbPerDps = 16.4f;
constexpr float kStandardGravity = 9.80665f;  // m/s^2 per g, standard gravity
constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

// ---- AK09916 register map — flat, NO banks (AK09916 Sec. 11) -----------
// This is a completely separate die with its own tiny register map,
// reached at its own fixed I2C address once ICM_PIN_CFG.BYPASS_EN is set.
constexpr uint8_t kMagRegWia1  = 0x00;  // Sec. 11.3.1 — Company ID
constexpr uint8_t kMagRegWia2  = 0x01;  // Sec. 11.3.1 — Device ID
constexpr uint8_t kMagRegSt1   = 0x10;  // Sec. 11.3.3 — Status 1 (DRDY)
constexpr uint8_t kMagRegHxl   = 0x11;  // Sec. 11.3.4 — burst-read start
constexpr uint8_t kMagRegCntl2 = 0x31;  // Sec. 11.3.8 — mode control
constexpr uint8_t kMagRegCntl3 = 0x32;  // Sec. 11.3.9 — soft reset

constexpr uint8_t kMagWia1Expected = 0x48;  // AK09916 Sec. 11.3.1: fixed Company ID
constexpr uint8_t kMagWia2Expected = 0x09;  // AK09916 Sec. 11.3.1: fixed Device ID

constexpr uint8_t kMagSt1Drdy = 1u << 0;  // Sec. 11.3.3: "1" = data ready
constexpr uint8_t kMagSt2Hofl = 1u << 3;  // Sec. 11.3.6: magnetic sensor overflow

// CNTL2 (Sec. 11.3.8) MODE[4:0]: "00001" = Single measurement mode — one
// conversion, then the AK09916 auto-returns to power-down (Sec. 9.3).
constexpr uint8_t kMagCntl2SingleMeasurement = 0b00001;
// CNTL3 (Sec. 11.3.9) bit 0: SRST, soft reset; auto-clears after reset.
constexpr uint8_t kMagCntl3SoftReset = 0x01;

constexpr float kMagUtPerLsb = 0.15f;  // AK09916 Sec. 8.3: BSE, typical sensitivity

}  // namespace

Icm20948Driver::Icm20948Driver(uint8_t i2c_address) : i2c_address_(i2c_address) {}

// ---- ICM-20948 core: register-bank plumbing -----------------------------

bool Icm20948Driver::selectBank(uint8_t bank) {
    if (current_bank_ == bank) {
        return true;  // ICM Sec. 7: REG_BANK_SEL persists until rewritten
    }
    Wire.beginTransmission(i2c_address_);
    Wire.write(kRegRegBankSel);
    Wire.write(static_cast<uint8_t>(bank << kRegBankSelShift));
    if (Wire.endTransmission() != 0) {
        return false;  // leave current_bank_ untouched: unknown state, retry next time
    }
    current_bank_ = bank;
    return true;
}

bool Icm20948Driver::writeCoreRegister(uint8_t bank, uint8_t reg, uint8_t value) {
    if (!selectBank(bank)) {
        return false;
    }
    Wire.beginTransmission(i2c_address_);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;  // 0 = the slave ACKed (see i2c_scan.cpp)
}

bool Icm20948Driver::readCoreRegisters(uint8_t bank, uint8_t reg, uint8_t* buffer, uint8_t length) {
    if (!selectBank(bank)) {
        return false;
    }
    Wire.beginTransmission(i2c_address_);
    Wire.write(reg);
    // false = repeated START, not STOP: keeps the bus so the read below
    // targets the register we just addressed (bmp384_driver.cpp convention).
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

// ---- AK09916 magnetometer: separate device, separate address -----------

bool Icm20948Driver::writeMagRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(kMagI2cAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool Icm20948Driver::readMagRegisters(uint8_t reg, uint8_t* buffer, uint8_t length) {
    Wire.beginTransmission(kMagI2cAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    uint8_t received = Wire.requestFrom(kMagI2cAddress, length);
    if (received != length) {
        return false;
    }
    for (uint8_t i = 0; i < length; ++i) {
        buffer[i] = Wire.read();
    }
    return true;
}

// ---- Accel + gyro: free-running data-ready handshake --------------------

bool Icm20948Driver::isAccelGyroDataReady(bool& ready_out) {
    uint8_t status = 0;
    if (!readCoreRegisters(kBank0, kRegIntStatus1, &status, 1)) {
        ready_out = false;
        return false;  // I2C fault — caller treats this as "not ready"
    }
    ready_out = (status & kIntStatus1RawDataRdy) != 0;  // ICM Sec. 8.13
    return true;
}

bool Icm20948Driver::burstReadAccelGyro() {
    uint8_t raw[12];
    // ICM Sec. 8.18-8.29: ACCEL_XOUT_H..GYRO_ZOUT_L are 12 contiguous
    // bytes — accel(x,y,z) then gyro(x,y,z), each axis a 16-bit two's-
    // complement count, high byte first. (TEMP_OUT_H/L, Sec. 8.30/8.31,
    // follow immediately after but ImuSample has no temperature field, so
    // the burst stops here rather than reading two bytes we'd discard.)
    if (!readCoreRegisters(kBank0, kRegAccelXoutH, raw, sizeof(raw))) {
        return false;
    }

    auto combineBigEndian = [](uint8_t hi, uint8_t lo) -> int16_t {
        return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    };
    int16_t ax = combineBigEndian(raw[0], raw[1]);
    int16_t ay = combineBigEndian(raw[2], raw[3]);
    int16_t az = combineBigEndian(raw[4], raw[5]);
    int16_t gx = combineBigEndian(raw[6], raw[7]);
    int16_t gy = combineBigEndian(raw[8], raw[9]);
    int16_t gz = combineBigEndian(raw[10], raw[11]);

    // ICM Sec. 3.2: divide by the LSB/g sensitivity for our +/-16g range,
    // then convert g -> m/s^2 (accel_mps2 is the unit hal.h commits to).
    last_good_.accel_mps2[0] = (static_cast<float>(ax) / kAccelLsbPerG) * kStandardGravity;
    last_good_.accel_mps2[1] = (static_cast<float>(ay) / kAccelLsbPerG) * kStandardGravity;
    last_good_.accel_mps2[2] = (static_cast<float>(az) / kAccelLsbPerG) * kStandardGravity;

    // ICM Sec. 3.1: divide by the LSB/(dps) sensitivity for our +/-2000 dps
    // range, then convert deg/s -> rad/s. hal.h's `gyro_rps` field name
    // already commits to radians/second — this is the one place that unit
    // conversion happens in this driver.
    last_good_.gyro_rps[0] = (static_cast<float>(gx) / kGyroLsbPerDps) * kDegToRad;
    last_good_.gyro_rps[1] = (static_cast<float>(gy) / kGyroLsbPerDps) * kDegToRad;
    last_good_.gyro_rps[2] = (static_cast<float>(gz) / kGyroLsbPerDps) * kDegToRad;
    return true;
}

// ---- Magnetometer: one-shot conversion handshake -------------------------

bool Icm20948Driver::triggerMagMeasurement() {
    // AK09916 Sec. 11.3.8/9.3: writing MODE[4:0]=00001 starts exactly one
    // conversion; the AK09916 returns to power-down automatically when
    // it's done, so single-measurement mode must be re-selected for every
    // reading — there is no "keep converting" bit to leave set (that would
    // be one of the continuous modes 1-4, which this driver deliberately
    // avoids so the conversion cadence stays driven by our own poll loop
    // rather than free-running independently of it).
    return writeMagRegister(kMagRegCntl2, kMagCntl2SingleMeasurement);
}

bool Icm20948Driver::isMagDataReady(bool& ready_out) {
    uint8_t st1 = 0;
    if (!readMagRegisters(kMagRegSt1, &st1, 1)) {
        ready_out = false;
        return false;  // I2C fault — caller treats this as "not ready"
    }
    ready_out = (st1 & kMagSt1Drdy) != 0;  // AK09916 Sec. 11.3.3
    return true;
}

bool Icm20948Driver::finishMagConversion() {
    uint8_t raw[8];
    // AK09916 Sec. 11.3.4/11.3.6: burst-read HXL..HZH (6 bytes) + TMPS
    // (dummy byte, unused) + ST2 in one transaction. Reading ST2 is
    // REQUIRED, not just a status check — it's what releases the
    // AK09916's internal "protect data while being read" latch so the
    // NEXT conversion's results can land in these registers.
    if (!readMagRegisters(kMagRegHxl, raw, sizeof(raw))) {
        return false;
    }

    uint8_t st2 = raw[7];
    if (st2 & kMagSt2Hofl) {
        // AK09916 Sec. 11.3.6: HOFL = magnetic sensor overflow (field
        // strength exceeded the sensor's representable range — e.g. next
        // to a pyro channel's solenoid). Discard rather than report a
        // clipped/garbage field; last_good_.mag_ut keeps its previous
        // value per the fault-tolerance contract.
        return false;
    }

    // AK09916 is little-endian per axis (L byte at the LOWER address,
    // e.g. HXL=0x11 then HXH=0x12) — the OPPOSITE byte order from the
    // ICM-20948 core's accel/gyro registers above. Sec. 11.3.4.
    auto combineLittleEndian = [](uint8_t lo, uint8_t hi) -> int16_t {
        return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
    };
    int16_t mx = combineLittleEndian(raw[0], raw[1]);
    int16_t my = combineLittleEndian(raw[2], raw[3]);
    int16_t mz = combineLittleEndian(raw[4], raw[5]);

    // AK09916 Sec. 8.3: BSE (sensitivity) = 0.15 uT (microtesla) per LSB, typical.
    last_good_.mag_ut[0] = static_cast<float>(mx) * kMagUtPerLsb;
    last_good_.mag_ut[1] = static_cast<float>(my) * kMagUtPerLsb;
    last_good_.mag_ut[2] = static_cast<float>(mz) * kMagUtPerLsb;
    return true;
}

// ---- init() / read() -----------------------------------------------------

bool Icm20948Driver::init() {
    // ---- ICM-20948 core bring-up (Bank 0) ----
    uint8_t who = 0;
    if (!readCoreRegisters(kBank0, kRegWhoAmI, &who, 1)) {
        return false;  // sensor not answering at i2c_address_
    }
    if (who != kWhoAmIExpected) {
        return false;  // wrong device at this address, or bad wiring
    }

    // Soft reset for a known register state (ICM Sec. 8.4, DEVICE_RESET).
    // init() runs once at boot, before the 100 Hz loop starts, so a short
    // blocking settle time here does not violate read()'s non-blocking
    // requirement — same allowance BMP384Driver::init() takes. NOTE: the
    // ICM datasheet's electrical-characteristics start-up-time tables
    // (Sec. 3.1/3.2) did not extract cleanly from the PDF via pdftotext —
    // the numeric columns landed misaligned against their row labels — so
    // rather than transcribe a possibly-wrong number, this uses a
    // conservative 20 ms, comfortably longer than any commonly documented
    // ICM-20948 reset settle time. Worth re-checking against the original
    // PDF tables directly if this ever needs to be tightened.
    if (!writeCoreRegister(kBank0, kRegPwrMgmt1, kPwrMgmt1DeviceReset)) {
        return false;
    }
    delay(20);

    // Wake from sleep and select CLKSEL=1 (auto PLL-if-ready else internal
    // oscillator) — reset default has SLEEP=1 (Sec. 8.4 reset value 0x41),
    // and the datasheet requires CLKSEL in 1..5 for full gyro performance.
    if (!writeCoreRegister(kBank0, kRegPwrMgmt1, kPwrMgmt1WakeClkselAuto)) {
        return false;
    }

    // Enable all accel + gyro axes (ICM Sec. 8.5: 0x00 = both fully on).
    if (!writeCoreRegister(kBank0, kRegPwrMgmt2, kPwrMgmt2AllSensorsOn)) {
        return false;
    }

    // ---- Full-scale range, DLPF, ODR (Bank 2) — see the FS-range comments
    // on kGyroFs2000dps / kAccelFs16g above for the "avoid clipping during
    // boost" rationale.
    if (!writeCoreRegister(kBank2, kRegGyroSmplrtDiv, 0x00)) {  // Sec. 10.1: divider=0 -> max ODR
        return false;
    }
    uint8_t gyro_config_1 = static_cast<uint8_t>(
        (kGyroDlpfCfg3 << kGyroDlpfCfgShift) |
        (kGyroFs2000dps << kGyroFsSelShift) |
        kGyroFchoiceEnableDlpf);
    if (!writeCoreRegister(kBank2, kRegGyroConfig1, gyro_config_1)) {
        return false;
    }

    if (!writeCoreRegister(kBank2, kRegAccelSmplrtDiv1, 0x00)) {  // Sec. 10.11: divider MSB=0
        return false;
    }
    if (!writeCoreRegister(kBank2, kRegAccelSmplrtDiv2, 0x00)) {  // Sec. 10.12: divider LSB=0 -> max ODR
        return false;
    }
    uint8_t accel_config = static_cast<uint8_t>(
        (kAccelDlpfCfg3 << kAccelDlpfCfgShift) |
        (kAccelFs16g << kAccelFsSelShift) |
        kAccelFchoiceEnableDlpf);
    if (!writeCoreRegister(kBank2, kRegAccelConfig, accel_config)) {
        return false;
    }

    // ---- Bypass mode: make the AK09916 reachable (Bank 0) ----
    // I2C_MST_EN must be 0 for BYPASS_EN to take effect (ICM Sec. 8.6);
    // it's already 0 at reset (Sec. 8.2) but written explicitly rather
    // than relying on POR (Power-On Reset) state.
    if (!writeCoreRegister(kBank0, kRegUserCtrl, kUserCtrlI2cMstDisabled)) {
        return false;
    }
    if (!writeCoreRegister(kBank0, kRegIntPinCfg, kIntPinCfgBypassEn)) {
        return false;
    }

    // ---- AK09916 magnetometer bring-up (now reachable at kMagI2cAddress) ----
    uint8_t wia1 = 0, wia2 = 0;
    if (!readMagRegisters(kMagRegWia1, &wia1, 1)) {
        return false;  // bypass didn't take, or AK09916 die not responding
    }
    if (!readMagRegisters(kMagRegWia2, &wia2, 1)) {
        return false;
    }
    if (wia1 != kMagWia1Expected || wia2 != kMagWia2Expected) {
        return false;  // wrong/missing device at the AK09916's fixed address
    }

    if (!writeMagRegister(kMagRegCntl3, kMagCntl3SoftReset)) {  // AK09916 Sec. 11.3.9
        return false;
    }
    // AK09916 Sec. 8.2 (electrical characteristics): Twait, the minimum
    // time between mode-setting register writes, is 100 us (microseconds).
    // init() may block briefly, so round up generously rather than race it.
    delayMicroseconds(200);

    // Arm the first single-measurement conversion now so read()'s mag
    // state machine (which starts at kTriggered, matching this write) can
    // go straight to polling instead of spending its first tick just
    // kicking off a conversion.
    if (!triggerMagMeasurement()) {
        return false;
    }

    accel_gyro_state_ = AccelGyroState::kWaitFirstSample;
    mag_state_ = MagState::kTriggered;
    last_good_ = ImuSample{};  // valid=false until the first good accel+gyro read
    return true;
}

bool Icm20948Driver::read(ImuSample& out) {
    // Two independent state machines, one step each per call — see the
    // big header comment for why the accel+gyro and magnetometer halves
    // of the ICM-20948 package need genuinely different shapes here.
    bool accel_gyro_fresh = false;

    // ---- Accel + gyro: one-time handshake, then unconditional streaming ----
    switch (accel_gyro_state_) {
        case AccelGyroState::kWaitFirstSample: {
            bool ready = false;
            if (isAccelGyroDataReady(ready) && ready) {
                accel_gyro_state_ = AccelGyroState::kStreaming;
            }
            // Not ready yet, or an I2C fault: stay here and retry next tick.
            break;
        }
        case AccelGyroState::kStreaming: {
            // ODR (~1.1 kHz at our chosen sample-rate-divider of 0) far
            // exceeds our tick rate, so every successful burst read here
            // is, by construction, a fresh sample — no need to re-poll a
            // data-ready bit once streaming has started.
            accel_gyro_fresh = burstReadAccelGyro();
            // On an I2C fault, stay in kStreaming and just retry next
            // tick rather than re-running the one-time handshake above.
            break;
        }
    }

    // ---- Magnetometer: one-shot trigger/wait/poll/read, own cadence ----
    switch (mag_state_) {
        case MagState::kIdle: {
            if (triggerMagMeasurement()) {
                mag_state_ = MagState::kTriggered;
            }
            // On I2C failure, stay in kIdle and retry the trigger next tick.
            break;
        }
        case MagState::kTriggered: {
            // One tick of headroom before the first DRDY (Data Ready)
            // poll — typical conversion time is 7.2-8.2 ms (AK09916 Sec.
            // 8.3, TSM), comparable to our own tick period, so polling on
            // the very next tick would usually just waste an I2C
            // transaction (same reasoning as BMP384Driver's
            // kMeasurementTriggered state).
            mag_state_ = MagState::kWaitingForData;
            break;
        }
        case MagState::kWaitingForData: {
            bool ready = false;
            if (isMagDataReady(ready) && ready) {
                mag_state_ = MagState::kDataReady;
            }
            // Not ready, or an I2C fault: stay here and retry next tick.
            break;
        }
        case MagState::kDataReady: {
            // Whether this succeeds or not, go back to kIdle so the next
            // tick triggers a fresh conversion rather than retrying a
            // burst-read that already failed once (BMP384Driver
            // convention). On success this updates last_good_.mag_ut; on
            // failure (I2C fault or HOFL overflow) the previous mag_ut is
            // left untouched.
            finishMagConversion();
            mag_state_ = MagState::kIdle;
            break;
        }
    }

    // Per the fault-tolerance contract in hal.h: out.valid reflects
    // whether a FRESH ACCEL+GYRO sample was just decoded this tick — the
    // flight controller's 100 Hz loop needs accel+gyro at full rate, and
    // gating validity on the magnetometer too would throttle the whole
    // IMU down to the magnetometer's much slower ~100+ ms conversion
    // cadence. mag_ut therefore always holds the most recently completed
    // magnetometer conversion, updated asynchronously at its own pace,
    // even on ticks where out.valid is true for a reason that has nothing
    // to do with the magnetometer. ImuSample (hal.h) has no separate
    // "mag is stale" flag, so this is a real, deliberate trade-off — not
    // an oversight — documented here for whoever consumes mag_ut next.
    out = last_good_;
    out.valid = accel_gyro_fresh;
    out.t_us = micros();
    return out.valid;
}

}  // namespace daedalus

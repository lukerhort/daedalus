// icm20948_driver.h — Teensy driver for the TDK InvenSense ICM-20948 9-axis
// IMU (Inertial Measurement Unit): 3-axis accelerometer + 3-axis gyroscope on
// the ICM-20948 die itself, plus a 3-axis AK09916 magnetometer die embedded
// in the same package and reached through the ICM-20948's I2C (Inter-
// Integrated Circuit, a two-wire sensor bus) bypass mode. See the "TWO DIES,
// TWO ADDRESSES" note below before touching the magnetometer code.
//
// This file lives in src/drivers/, not lib/hal/ or lib/flight/, per the rule
// in lib/hal/hal.h: real sensor drivers own Arduino.h and Wire.h, and the
// HAL/flight layers may never see either. Only main.cpp (the Teensy
// composition root) constructs this class and hands it to FlightController
// as an IImu&.
//
// Datasheets read fresh for this driver (downloaded and run through
// `pdftotext -layout` — a straight WebFetch of the PDFs came back as
// unreadable stream garbage, same lesson learned on the BMP384 driver):
//   - ICM-20948: TDK InvenSense document DS-000189, Revision 1.3
//     ("the ICM datasheet" in comments below).
//   - AK09916: Asahi Kasei Microdevices document 015007392-E-02, 2015/12
//     ("the AK09916 datasheet" in comments below). This is the magnetometer
//     die's OWN datasheet — its register map is completely different from
//     the ICM-20948's and is not documented in the ICM-20948 PDF at all
//     beyond "there is an aux I2C master that can reach it".
//
// ---- TWO DIES, TWO ADDRESSES, TWO REGISTER MAPS -------------------------
// The ICM-20948 package is physically two silicon dies: the ICM-20948 core
// (accel + gyro, our own I2C address, register banks 0-3) and a separate
// AK09916 magnetometer die (its own fixed I2C address 0x0C, a small totally
// different register map, ST1/CNTL2/etc.) that the ICM-20948 core exposes
// only through an internal auxiliary I2C master. Two ways to reach it:
//   (a) Have the ICM-20948 be an I2C master itself. talks to the AK09916
//       on our behalf over its internal aux bus, and shadows the result
//       into EXT_SLV_SENS_DATA_xx registers we then read over the main bus.
//   (b) Put the ICM-20948 into BYPASS mode (INT_PIN_CFG.BYPASS_EN, Sec.
//       8.6), which electrically shorts the aux bus onto the main SDA/SCL
//       pins so the AK09916 becomes a second ordinary device address on
//       the SAME bus our own Wire master is already on.
// We use (b): the Teensy is already a full I2C bus master, so there's no
// reason to configure the ICM-20948's internal I2C_MST_CTRL / I2C_SLV0_*
// machinery (Bank 3, Sec. 11) — that machinery exists for hosts that are
// NOT already a bus master (e.g. talking to the ICM-20948 over SPI). Bypass
// mode lets this driver's readMagRegisters()/writeMagRegister() just be a
// second, ordinary Wire transaction to address kMagI2cAddress, with its own
// tiny state machine, exactly like talking to a second sensor on the bus.
//
// ---- FOUR REGISTER BANKS -------------------------------------------------
// Unlike BMP384's flat register map, the ICM-20948 core has FOUR register
// banks (0-3, ICM datasheet Sec. 7) and register addresses REPEAT across
// banks — e.g. address 0x00 is WHO_AM_I in Bank 0 but GYRO_SMPLRT_DIV in
// Bank 2. REG_BANK_SEL lives at address 0x7F in EVERY bank (Type "ALL" in
// the datasheet) and its bits 5:4 select which bank the OTHER addresses
// mean until it's written again. Every helper below takes an explicit bank
// argument and selectBank() is called before every raw register access;
// selectBank() caches the last-selected bank and skips the write (no I2C
// transaction) if we're already there, so steady-state read() ticks (which
// only ever touch Bank 0) cost nothing extra once init() leaves us parked
// on Bank 0.
//
// ---- NON-BLOCKING CONTRACT, AND WHY IT LOOKS DIFFERENT FROM BMP384 -------
// BMP384 has one conversion pipeline. driven by "forced mode": trigger,
// poll, read, repeat. The ICM-20948 genuinely has TWO independent
// pipelines running at very different rates, so this driver runs TWO
// independent one-step-per-tick state machines side by side rather than
// forcing everything through one BMP384-shaped sequence:
//   - Accel + gyro (ICM core, Bank 0): once configured and out of sleep,
//     these free-run continuously at ~1.1 kHz (ICM datasheet Sec. 10.1/
//     10.11-10.12 ODR formulas at our chosen sample-rate-divider of 0) —
//     far faster than the ~100 Hz tick this driver is designed for. So
//     after a one-time "wait for the first sample to exist" handshake
//     (polling INT_STATUS_1.RAW_DATA_0_RDY_INT, Sec. 8.13), read() just
//     burst-reads the data registers unconditionally every tick: the
//     sensor is guaranteed to have produced fresh data since our last
//     read given how much faster its ODR (Output Data Rate) is than our
//     poll rate. One I2C transaction per tick, always fresh.
//   - Magnetometer (AK09916, via bypass): single-measurement mode is a
//     one-shot conversion, much like BMP384's forced mode, so THIS half of
//     the driver does mirror BMP384's trigger/wait/poll/read shape (AK09916
//     datasheet Sec 9.3/11.3.8: write CNTL2 MODE=00001, poll ST1.DRDY,
//     burst-read HXL..ST2). Typical conversion time is 7.2-8.2 ms (AK09916
//     datasheet Sec. 8.3, TSM), comparable to our own tick period, so it
//     gets the same "one tick of headroom before the first poll" pattern
//     BMP384 uses.
// Because these two pipelines run at very different natural rates, this
// driver reports `valid = true` on the tick a fresh ACCEL+GYRO sample
// completes (the flight controller's 100 Hz loop needs that at full rate);
// `mag_ut` always holds the most recently completed magnetometer
// conversion, updated independently and asynchronously at its own slower
// natural cadence. hal.h's ImuSample has no separate "mag is stale" flag,
// so this is a real, documented limitation — see the driver's .cpp for
// where this trade-off is made, and the task report for why.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class Icm20948Driver : public IImu {
public:
    // AD0 pin selects the ICM-20948's own I2C address: tied low => 0x68,
    // tied high => 0x69 (ICM datasheet Sec. 9, "the address of the one of
    // the devices should be b1101000 (AD0 low) ... b1101001 (AD0 high)").
    // ASSUMPTION: unlike BMP384 (confirmed alive at 0x77 by i2c_scan.cpp in
    // this repo), no bench scan in this repo has yet confirmed which way
    // AD0 is wired for this board. 0x68 (AD0 low) is the more common
    // default on generic ICM-20948 breakout modules, so it's used here as
    // the default; run i2c_scan.cpp / icm20948_bench.cpp to confirm and
    // pass the other value to the constructor if wrong.
    static constexpr uint8_t kDefaultI2cAddress = 0x68;

    // AK09916 magnetometer die: FIXED 7-bit I2C address, no address pin
    // (AK09916 datasheet Sec. 10.1.1.4, Fig. 10.4: "The slave address of
    // AK09916 is 0Ch"). Only reachable at all once bypass mode is enabled
    // in init() — see the "TWO DIES" note above.
    static constexpr uint8_t kMagI2cAddress = 0x0C;

    explicit Icm20948Driver(uint8_t i2c_address = kDefaultI2cAddress);

    // One-time setup, called once from setup(), never from the 100 Hz tick:
    //  - confirm WHO_AM_I on the ICM-20948 core,
    //  - soft-reset, wake from sleep, select a PLL clock source,
    //  - enable accel + gyro, configure full-scale range/DLPF/ODR,
    //  - enable bypass mode so the AK09916 becomes reachable,
    //  - confirm WIA1/WIA2 on the AK09916, soft-reset it, arm the first
    //    single-measurement conversion.
    // Returns false if either die doesn't answer or reports the wrong ID.
    bool init();

    // IImu — called once per 100 Hz tick. Advances TWO independent internal
    // state machines (accel+gyro, magnetometer) by one step each; never
    // blocks. out.valid is true only on the tick a fresh accel+gyro burst
    // read just completed (see the big comment above for why the
    // magnetometer doesn't gate validity the same way); on every other
    // tick (waiting on either sensor, or an I2C fault) out.valid is false
    // but every field still holds the last known good reading, per the
    // fault-tolerance contract in hal.h.
    bool read(ImuSample& out) override;

private:
    // ---- ICM-20948 core: register-bank plumbing -------------------------
    // Every ICM-20948 register access must specify which of the four banks
    // (ICM datasheet Sec. 7) it targets; selectBank() only issues the
    // REG_BANK_SEL write (address 0x7F, valid in every bank) when the
    // cached current_bank_ differs, so repeated same-bank access (the
    // steady-state read() case, always Bank 0) costs no extra I2C traffic.
    bool selectBank(uint8_t bank);
    bool writeCoreRegister(uint8_t bank, uint8_t reg, uint8_t value);
    bool readCoreRegisters(uint8_t bank, uint8_t reg, uint8_t* buffer, uint8_t length);

    // ---- AK09916 magnetometer: separate device, separate address --------
    // These never touch REG_BANK_SEL — the AK09916 has its own small flat
    // register map (AK09916 datasheet Sec. 11) and is a wholly separate
    // I2C device address once bypass mode is enabled.
    bool writeMagRegister(uint8_t reg, uint8_t value);
    bool readMagRegisters(uint8_t reg, uint8_t* buffer, uint8_t length);

    // ---- Accel + gyro: free-running data-ready handshake -----------------
    bool isAccelGyroDataReady(bool& ready_out);
    bool burstReadAccelGyro();  // decodes into last_good_.accel_mps2/gyro_rps

    enum class AccelGyroState : uint8_t {
        kWaitFirstSample,  // one-time: poll until the sensor has ever produced data
        kStreaming,        // ODR (~1.1 kHz) >> our tick rate: just burst-read every tick
    };

    // ---- Magnetometer: one-shot conversion handshake ---------------------
    // Mirrors BMP384's forced-mode shape because the AK09916's single-
    // measurement mode genuinely IS a one-shot trigger/wait/poll/read
    // pipeline (AK09916 datasheet Sec. 9.3), unlike the free-running
    // accel/gyro above.
    bool triggerMagMeasurement();
    bool isMagDataReady(bool& ready_out);
    bool finishMagConversion();  // decodes into last_good_.mag_ut

    enum class MagState : uint8_t {
        kIdle,             // ready to trigger a new single-measurement conversion
        kTriggered,        // CNTL2 write just sent; give it one tick before polling
        kWaitingForData,   // polling ST1.DRDY
        kDataReady,        // AK09916 signaled ready; burst-read + scale next
    };

    uint8_t i2c_address_;                 // ICM-20948 core address (0x68 or 0x69)
    uint8_t current_bank_ = 0xFF;         // sentinel: force a REG_BANK_SEL on first access
    AccelGyroState accel_gyro_state_ = AccelGyroState::kWaitFirstSample;
    MagState       mag_state_        = MagState::kIdle;
    ImuSample      last_good_{};           // valid=false until the first good accel+gyro read
};

}  // namespace daedalus

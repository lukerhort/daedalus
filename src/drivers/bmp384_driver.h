// bmp384_driver.h — Teensy driver for the Bosch BMP384 barometric pressure
// sensor (I2C — Inter-Integrated Circuit, a two-wire sensor bus).
//
// This file lives in src/drivers/, not lib/hal/ or lib/flight/, per the
// rule in lib/hal/hal.h: real sensor drivers own Arduino.h and Wire.h, and
// the HAL/flight layers may never see either. Only main.cpp (the Teensy
// composition root) constructs this class and hands it to FlightController
// as an IBarometer&.
//
// Datasheet: Bosch Sensortec BMP384, document BST-BMP384-DS003-11,
// Revision_1.0_112020 ("the datasheet" in comments below). BMP384 is a
// distinct part from BMP388/BMP390 — its register map and trim-coefficient
// compensation formula (Sec. 9) were read fresh from this document, not
// carried over from another Bosch part.
//
// Non-blocking contract: read() never blocks. It advances an explicit
// state machine by exactly one step per call and is meant to be driven at
// the scheduler's 100 Hz tick. init() is the one exception — it runs once
// at boot, before the 100 Hz loop starts, so a couple of milliseconds of
// blocking there is fine and standard practice.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class Bmp384Driver : public IBarometer {
public:
    // SDO tied to VDDIO gives slave address 0x77 (datasheet Sec. 6.1);
    // this is the wiring confirmed alive by src/bench/i2c_scan.cpp. SDO
    // tied to GND instead would give 0x76.
    static constexpr uint8_t kDefaultI2cAddress = 0x77;

    explicit Bmp384Driver(uint8_t i2c_address = kDefaultI2cAddress);

    // One-time setup: confirm CHIP_ID, soft-reset to a known state, read
    // the NVM (non-volatile memory) trim coefficients once, and configure
    // oversampling. Returns false if the chip doesn't answer or reports
    // the wrong CHIP_ID. Call once from setup(), never from the 100 Hz
    // tick.
    bool init();

    // IBarometer — called once per 100 Hz tick. Advances the internal
    // state machine by exactly one step; never blocks. `out.valid` is
    // true only on the tick a fresh conversion just completed; on every
    // other tick (waiting on the sensor, or an I2C fault) `out.valid` is
    // false but out.pressure_pa / out.temperature_c still hold the last
    // known good reading, per the fault-tolerance contract in hal.h.
    bool read(BaroSample& out) override;

private:
    // Non-blocking measurement cycle (datasheet Sec. 3.3.2, forced mode):
    // trigger a single conversion, poll STATUS until the sensor reports
    // done, then burst-read and compensate. One state transition per
    // read() call — never a loop, never a delay.
    enum class State : uint8_t {
        kIdle,                 // ready to start a new measurement
        kMeasurementTriggered, // PWR_CTRL write just sent; give it one tick
        kWaitingForData,       // polling STATUS.drdy_press / drdy_temp
        kDataReady,            // sensor signaled ready; burst-read + compensate next
    };

    // Calibration ("trim") coefficients as they come off the wire, before
    // the datasheet's Sec. 9.1 floating-point scaling is applied. Sizes
    // and signedness are exactly Table 23 in the datasheet — BMP384's own
    // trim layout, not assumed from a similar chip.
    struct RawTrim {
        uint16_t par_t1;
        uint16_t par_t2;
        int8_t   par_t3;
        int16_t  par_p1;
        int16_t  par_p2;
        int8_t   par_p3;
        int8_t   par_p4;
        uint16_t par_p5;
        uint16_t par_p6;
        int8_t   par_p7;
        int8_t   par_p8;
        int16_t  par_p9;
        int8_t   par_p10;
        int8_t   par_p11;
    };

    // Trim coefficients after the Sec. 9.1 power-of-two scaling — these
    // are what the Sec. 9.2/9.3 compensation formulas actually consume.
    struct FloatTrim {
        float par_t1 = 0, par_t2 = 0, par_t3 = 0;
        float par_p1 = 0, par_p2 = 0, par_p3 = 0, par_p4 = 0, par_p5 = 0;
        float par_p6 = 0, par_p7 = 0, par_p8 = 0, par_p9 = 0, par_p10 = 0, par_p11 = 0;
    };

    bool writeRegister(uint8_t reg, uint8_t value);
    bool readRegisters(uint8_t reg, uint8_t* buffer, uint8_t length);

    void convertTrim(const uint8_t raw_bytes[21]);
    float compensateTemperature(uint32_t raw_temp);
    float compensatePressure(uint32_t raw_press);

    bool triggerMeasurement();
    bool isDataReady(bool& ready_out);
    bool finishConversion(BaroSample& sample_out);

    uint8_t   i2c_address_;
    FloatTrim trim_{};
    float     t_lin_ = 0.0f; // compensated temperature; pressure formula depends on it (Sec. 9)
    State     state_ = State::kIdle;
    BaroSample last_good_{}; // valid=false until the first successful conversion
};

}  // namespace daedalus

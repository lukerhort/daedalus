// sim_barometer.h — IBarometer implementation for SITL.
//
// Returns a settable, held sample instead of talking to real hardware.
// Task 1 scope is a fixed default (sea-level-ish, always valid); later
// scenario tests (Task 4/5's SITL suite) call set_sample() per tick to
// script a synthetic trajectory through the same HAL interface flight
// logic already consumes on real hardware.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class SimBarometer : public IBarometer {
public:
    bool read(BaroSample& out) override {
        out = sample_;
        return sample_.valid;
    }

    // Scenario hook: script the next reading returned by read().
    void set_sample(const BaroSample& sample) { sample_ = sample; }

private:
    // Default fixture: standard sea-level pressure/temperature, valid.
    // Not a real-world altitude claim — just a stable constant for the
    // Task 1 smoke test. Scenario tests override via set_sample().
    BaroSample sample_ = [] {
        BaroSample s;
        s.pressure_pa = 101325.0f;
        s.temperature_c = 20.0f;
        s.valid = true;
        return s;
    }();
};

}  // namespace daedalus

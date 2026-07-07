// sim_pyro.h — IPyro implementation for SITL.
//
// fire() must never do anything resembling real hardware activation —
// there is none in SITL. It records that it was called (for scenario
// tests to assert deployment logic actually fired, e.g. Task 4's
// APOGEE -> DESCENT transition) and prints a clearly-tagged line so a
// human scanning the log can spot it immediately.

#pragma once
#include "../../lib/hal/hal.h"
#include <cstdio>

namespace daedalus {

class SimPyro : public IPyro {
public:
    bool continuity(uint8_t channel) override {
        (void)channel;
        return continuity_ok_;  // fixed fixture: igniter circuit looks continuous
    }

    void fire(uint8_t channel) override {
        ++fire_count_;
        last_fired_channel_ = channel;
        std::printf("SIM_PYRO_FIRE channel=%u\n", static_cast<unsigned>(channel));
    }

    // Test/harness hooks.
    void set_continuity(bool ok) { continuity_ok_ = ok; }
    uint32_t fire_count() const { return fire_count_; }
    uint8_t last_fired_channel() const { return last_fired_channel_; }

private:
    bool continuity_ok_ = true;
    uint32_t fire_count_ = 0;
    uint8_t last_fired_channel_ = 0;
};

}  // namespace daedalus

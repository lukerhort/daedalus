// sim_clock.h — IClock implementation for SITL (Software-In-The-Loop).
//
// Flight logic must never read wall-clock time directly (see hal.h) — in
// SITL there is no real time to read anyway, since a scenario should run
// as fast as the desktop CPU allows, not in lockstep with real seconds.
// SimClock is a plain counter that the test harness (or sitl/sim/main.cpp)
// advances by exactly one tick's worth of microseconds per step, giving
// scenario tests full, deterministic control over "when" things happen.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class SimClock : public IClock {
public:
    uint32_t now_us() override { return t_us_; }

    // Test/harness hook — advance the fake clock by one tick.
    void advance_us(uint32_t delta_us) { t_us_ += delta_us; }

    // Test/harness hook — jump directly to a specific time, e.g. to set
    // up a scenario's starting point without ticking through it.
    void set_us(uint32_t t_us) { t_us_ = t_us; }

private:
    uint32_t t_us_ = 0;
};

}  // namespace daedalus

// sim_battery_monitor.h — IBatteryMonitor implementation for SITL.
//
// Same held-sample / set_sample() pattern as the other Sim* classes (see
// sim_barometer.h). The settable voltage is the whole point here: Phase 5
// fault-injection scenarios need to script a pack voltage that sags over
// simulated time (a brownout) well before any real ADC (Analog-to-Digital
// Converter) circuit is chosen — this class is what lets that be tested
// in software today.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class SimBatteryMonitor : public IBatteryMonitor {
public:
    bool read(BatterySample& out) override {
        out = sample_;
        return sample_.valid;
    }

    // Scenario hook: script the next reading returned by read(), e.g. a
    // per-tick voltage ramp-down to simulate a brownout.
    void set_sample(const BatterySample& sample) { sample_ = sample; }

private:
    // Default fixture: an arbitrary healthy voltage, valid. Not tied to
    // any chosen cell count/chemistry — just a stable constant until a
    // scenario test overrides it via set_sample().
    BatterySample sample_ = [] {
        BatterySample s;
        s.voltage_v = 7.6f;
        s.valid = true;
        return s;
    }();
};

}  // namespace daedalus

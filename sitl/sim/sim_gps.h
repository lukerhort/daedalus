// sim_gps.h — IGps implementation for SITL. See sim_barometer.h for the
// same held-sample / set_sample() pattern.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class SimGps : public IGps {
public:
    bool read(GpsSample& out) override {
        out = sample_;
        return sample_.fix;
    }

    void set_sample(const GpsSample& sample) { sample_ = sample; }

private:
    // Default fixture: a fixed position in the Denver, CO area (this
    // project's real-world test location) with a plausible fix. Just a
    // stable constant for the Task 1 smoke test.
    GpsSample sample_ = [] {
        GpsSample s;
        s.lat_deg = 39.7392;
        s.lon_deg = -104.9903;
        s.alt_msl_m = 1609.0f;
        s.num_sats = 8;
        s.fix = true;
        return s;
    }();
};

}  // namespace daedalus

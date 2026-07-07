// sim_imu.h — IImu implementation for SITL. See sim_barometer.h for the
// same held-sample / set_sample() pattern.

#pragma once
#include "../../lib/hal/hal.h"

namespace daedalus {

class SimImu : public IImu {
public:
    bool read(ImuSample& out) override {
        out = sample_;
        return sample_.valid;
    }

    void set_sample(const ImuSample& sample) { sample_ = sample; }

private:
    // Default fixture: resting level on a bench — gravity on the
    // body-frame Z axis, no rotation, a plausible mid-latitude magnetic
    // field. Just a stable constant for the Task 1 smoke test.
    ImuSample sample_ = [] {
        ImuSample s;
        s.accel_mps2[0] = 0.0f;
        s.accel_mps2[1] = 0.0f;
        s.accel_mps2[2] = 9.81f;
        s.gyro_rps[0] = 0.0f;
        s.gyro_rps[1] = 0.0f;
        s.gyro_rps[2] = 0.0f;
        s.mag_ut[0] = 20.0f;
        s.mag_ut[1] = 5.0f;
        s.mag_ut[2] = 45.0f;
        s.valid = true;
        return s;
    }();
};

}  // namespace daedalus

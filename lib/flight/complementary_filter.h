// complementary_filter.h — fuses IBarometer + IImu readings into a single
// altitude/velocity estimate. Platform-free, HAL-only, same rule as the
// rest of lib/flight/.
//
// THE PROBLEM: two independent altitude estimates exist, each bad in a
// different way.
//   - Barometer-derived altitude is accurate over time, but noisy
//     sample-to-sample and slow to respond to fast changes (see Task 4's
//     own placeholder derivative, which turned out to be so noise-
//     sensitive that ShouldReachApogee needed a sustained-duration check
//     just to tolerate it — this filter is the real fix for that).
//   - IMU-derived altitude, obtained by integrating acceleration twice
//     (accel -> velocity -> position), is very responsive to fast
//     changes but drifts significantly over time because integration
//     accumulates any small bias/error.
//
// THE FIX: a complementary filter blends them — high-pass the IMU-
// derived estimate (trust it for fast changes, let its slow drift decay
// out) and low-pass the barometer estimate (trust it for the slow/true
// value, ignore its sample noise), combined with one weighting constant
// per blended quantity:
//
//   estimate = alpha * (previous_estimate + imu_derived_delta)
//              + (1 - alpha) * barometer_value
//
// This class applies that formula TWICE, cascaded — once to fuse
// velocity (IMU-integrated velocity vs. a barometer-derived velocity
// from consecutive altitude readings), then again to fuse altitude
// (IMU-integrated altitude, using the just-fused velocity, vs. the raw
// barometer altitude). This two-stage shape (rather than fusing altitude
// alone and differentiating the result for velocity) is standard practice
// in amateur/high-power rocketry altimeter firmware, and avoids
// re-introducing the exact derivative-noise problem this filter exists
// to fix. alpha_velocity_/alpha_altitude_ were tuned experimentally
// against a known synthetic trajectory — see
// sitl/tests/test_complementary_filter.py for the tuning experiment and
// the chosen values' error bounds.
//
// NOT a Kalman filter — that's an explicit, deliberate scope cut for this
// project (see the task brief); this is intentionally the simpler,
// hand-tunable complementary filter.
//
// LIMITATION (documented, not fixed here): this assumes the IMU's body
// Z axis is the vertical/boost axis, i.e. the vehicle is not tumbling.
// A full 3D attitude estimate (quaternion or similar) would remove this
// assumption but is out of scope for this filter.

#pragma once
#include "../hal/hal.h"

namespace daedalus {

class ComplementaryFilter {
public:
    // Tuned empirically in sitl/alpha_tuning_experiment.cpp (not part of
    // the automated test suite — a standalone, reproducible sweep tool)
    // against the same idealized boost+coast+descent trajectory
    // sitl/tests/test_complementary_filter.py uses, but with a plausible
    // small accelerometer bias (0.15 m/s^2) and barometer sample noise
    // (3 Pa std dev) added, since a noiseless/bias-free trajectory can't
    // actually distinguish one alpha choice from another — every pair
    // tracks a perfect trajectory almost exactly. With that noise/bias
    // added, alpha_velocity=0.99 minimized max velocity error (the
    // signal ShouldReachApogee/ShouldLand consume most directly) while
    // alpha_altitude=0.97 kept bias-driven altitude drift low over the
    // trajectory's ~7.5 s — higher alpha_altitude values (0.99+) traded
    // a small noiseless-case improvement for meaningfully worse long-run
    // drift once a realistic bias was present. Revisit if real hardware
    // calibration ever gives actual noise/bias figures to tune against.
    static constexpr float kDefaultAlphaVelocity = 0.99f;
    static constexpr float kDefaultAlphaAltitude = 0.97f;

    explicit ComplementaryFilter(float alpha_velocity = kDefaultAlphaVelocity,
                                 float alpha_altitude = kDefaultAlphaAltitude);

    // One-tick update. `now_us` is this tick's IClock reading; the filter
    // tracks the previous call's timestamp internally to derive dt_s, the
    // same pattern FlightController's transition conditions use for
    // sustained-duration checks. Either sample may be `invalid` per the
    // usual HAL convention — see the .cpp for exactly how each degraded
    // case (baro-only, IMU-only, neither) is handled; this never crashes
    // or produces garbage, it degrades to holding/dead-reckoning.
    void update(const BaroSample& baro, const ImuSample& imu, uint32_t now_us);

    float altitude_m() const { return altitude_m_; }
    float velocity_mps() const { return velocity_mps_; }

private:
    // Barometric (International Standard Atmosphere) altitude relative to
    // a pad-pressure baseline captured from the first valid baro sample —
    // same formula and same "no separate ground calibration needed"
    // reasoning as Task 4's placeholder used.
    float baroAltitudeM(float pressure_pa);

    float alpha_velocity_;
    float alpha_altitude_;

    bool  pad_pressure_captured_ = false;
    float pad_pressure_pa_       = 0.0f;

    bool  have_prev_time_        = false;
    uint32_t prev_time_us_       = 0;

    bool  have_prev_baro_altitude_ = false;
    float prev_baro_altitude_m_    = 0.0f;

    float altitude_m_   = 0.0f;
    float velocity_mps_ = 0.0f;
};

}  // namespace daedalus

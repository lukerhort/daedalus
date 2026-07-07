// complementary_filter.cpp — see complementary_filter.h for the two-stage
// design (velocity fusion, then altitude fusion) and the alpha tuning
// pointer.

#include "complementary_filter.h"
#include <cmath>

namespace daedalus {

namespace {
constexpr float kStandardGravity = 9.80665f;  // m/s^2, standard gravity
// Never integrate across a gap longer than this — caps the damage from a
// long sensor/clock dropout instead of letting dead-reckoning produce an
// arbitrarily large jump when a valid sample finally returns.
constexpr float kMaxDtS = 1.0f;
}  // namespace

ComplementaryFilter::ComplementaryFilter(float alpha_velocity, float alpha_altitude)
    : alpha_velocity_(alpha_velocity), alpha_altitude_(alpha_altitude) {}

float ComplementaryFilter::baroAltitudeM(float pressure_pa) {
    if (!pad_pressure_captured_) {
        // First valid baro sample becomes the pad reference — altitude_m_
        // reads ~0 at the pad with no separate ground-calibration step,
        // same convention Task 4's placeholder used.
        pad_pressure_pa_ = pressure_pa;
        pad_pressure_captured_ = true;
    }
    return 44330.0f * (1.0f - std::pow(pressure_pa / pad_pressure_pa_, 1.0f / 5.255f));
}

void ComplementaryFilter::update(const BaroSample& baro, const ImuSample& imu, uint32_t now_us) {
    float dt_s = 0.0f;
    if (have_prev_time_) {
        uint32_t dt_us = now_us - prev_time_us_;  // unsigned wraparound (clock going
                                                    // "backwards") lands as a huge dt_us,
                                                    // which the cap below catches too.
        dt_s = static_cast<float>(dt_us) * 1.0e-6f;
        if (dt_s > kMaxDtS) {
            dt_s = kMaxDtS;
        }
    }
    prev_time_us_ = now_us;
    have_prev_time_ = true;

    if (dt_s <= 0.0f) {
        return;  // first-ever call: nothing to integrate against yet
    }

    if (!baro.valid && !imu.valid) {
        // Hold the last estimate entirely. prev_time_us_ already advanced
        // above, so whenever a valid sample returns, its dt_s correctly
        // spans the whole gap (subject to the kMaxDtS cap) rather than
        // silently pretending no time passed.
        return;
    }

    if (imu.valid) {
        // Body Z axis assumed to be the vertical/boost axis (documented
        // limitation — see the header). An accelerometer reads specific
        // force, so subtracting standard gravity recovers the vehicle's
        // true world-frame vertical acceleration: 0 at rest, positive
        // during boost, ~0 in coast (matches Task 4's flight.cpp comment
        // on the same physics).
        float net_accel_mps2 = imu.accel_mps2[2] - kStandardGravity;

        // Stage 1 — velocity: IMU term is a plain forward integration of
        // acceleration; the barometer term is the raw sample-to-sample
        // altitude derivative. That derivative is noisy on its own (see
        // Task 4's ShouldReachApogee comment), which is exactly why its
        // blend weight (1 - alpha_velocity_) is kept small.
        float velocity_imu_term = velocity_mps_ + net_accel_mps2 * dt_s;

        if (baro.valid) {
            float baro_altitude_m = baroAltitudeM(baro.pressure_pa);
            float velocity_baro_term = have_prev_baro_altitude_
                ? (baro_altitude_m - prev_baro_altitude_m_) / dt_s
                : velocity_imu_term;  // no previous baro sample to derive from yet

            velocity_mps_ = alpha_velocity_ * velocity_imu_term +
                            (1.0f - alpha_velocity_) * velocity_baro_term;

            // Stage 2 — altitude, using the velocity just fused above.
            float altitude_imu_term = altitude_m_ + velocity_mps_ * dt_s;
            altitude_m_ = alpha_altitude_ * altitude_imu_term +
                          (1.0f - alpha_altitude_) * baro_altitude_m;

            prev_baro_altitude_m_ = baro_altitude_m;
            have_prev_baro_altitude_ = true;
        } else {
            // Baro invalid, IMU valid: dead-reckon on the IMU alone. No
            // barometer correction is available this tick, so drift will
            // accumulate until a valid baro sample returns — expected,
            // graceful degraded behavior, not a crash or garbage output.
            velocity_mps_ = velocity_imu_term;
            altitude_m_ = altitude_m_ + velocity_mps_ * dt_s;
        }
    } else {
        // IMU invalid, baro valid: no acceleration to integrate, so hold
        // velocity_mps_ and only refresh altitude toward the fresh
        // barometer reading — still projecting forward with the last
        // known velocity (rather than snapping straight to the raw baro
        // sample) so the estimate stays continuous.
        float baro_altitude_m = baroAltitudeM(baro.pressure_pa);
        float altitude_imu_term = altitude_m_ + velocity_mps_ * dt_s;
        altitude_m_ = alpha_altitude_ * altitude_imu_term +
                      (1.0f - alpha_altitude_) * baro_altitude_m;
        prev_baro_altitude_m_ = baro_altitude_m;
        have_prev_baro_altitude_ = true;
    }
}

}  // namespace daedalus

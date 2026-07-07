// flight.cpp — see flight.h. Phase 3 scope: state machine + transition
// conditions live here now. The complementary-filter estimator (Task 5)
// still doesn't — updatePlaceholderEstimate() is a deliberately simple
// stand-in until then.

#include "flight.h"
#include <cmath>   // sqrt, fabs, pow — placeholder altitude/velocity + magnitude math
#include <cstdio>  // snprintf — available on both Teensy and desktop

namespace daedalus {

namespace {
// Tuned for a placeholder implementation, not flight-qualified values —
// revisit once real motor/airframe data (or Task 5's less noisy velocity)
// is available.

// ARMED -> BOOST: 2.5 g sustained for 100 ms. Chosen well above any
// plausible handling/vibration noise on the pad, low enough to catch a
// modest motor's ignition transient quickly.
constexpr float    kBoostAccelThresholdMps2 = 24.5f;   // 2.5 g
constexpr uint32_t kBoostSustainUs          = 100000;  // 100 ms

// BOOST -> COAST: an accelerometer reads specific force, not gravity, so
// unpowered flight reads close to 0 m/s^2 (only drag) rather than 1 g.
// 0.2 g / 50 ms is deliberately a different band from the boost
// threshold above (hysteresis), so the two conditions can't chatter.
constexpr float    kCoastAccelThresholdMps2 = 2.0f;    // ~0.2 g
constexpr uint32_t kCoastSustainUs          = 50000;   // 50 ms

// COAST -> APOGEE: deadband around zero velocity, sustained, so noise
// right at the true peak doesn't flicker the transition. A raw tick-to-
// tick derivative of barometric altitude at 100 Hz is extremely
// noise-sensitive (a sub-Pascal pressure wobble implies several m/s of
// instantaneous "velocity"), so this needs the same sustained-duration
// treatment as ShouldBoost/ShouldCoast, not just a deadband.
constexpr float    kApogeeVelocityDeadbandMps = 0.5f;
constexpr uint32_t kApogeeSustainUs           = 50000;  // 50 ms

// DESCENT -> LANDED: both bands must hold simultaneously for 2 s.
constexpr float    kLandedVelocityThresholdMps = 0.5f;
constexpr float    kLandedAltitudeThresholdM   = 3.0f;
constexpr uint32_t kLandedSustainUs            = 2000000;  // 2 s

}  // namespace

const char* to_string(FlightState s) {
    switch (s) {
        case FlightState::PAD:     return "PAD";
        case FlightState::ARMED:   return "ARMED";
        case FlightState::BOOST:   return "BOOST";
        case FlightState::COAST:   return "COAST";
        case FlightState::APOGEE:  return "APOGEE";
        case FlightState::DESCENT: return "DESCENT";
        case FlightState::LANDED:  return "LANDED";
    }
    return "?";
}

// ---- Transition conditions ----------------------------------------------
// Every "since_us" in/out parameter below relies on one invariant: the
// caller (FlightController::step()) always advances IClock before
// calling step(), so now_us is never exactly 0 while a transition is
// being evaluated. That is what makes 0 a safe "not currently in a
// streak" sentinel instead of a separate bool flag.

bool ShouldArm(bool arm_switch_closed) {
    return arm_switch_closed;
}

bool ShouldBoost(float accel_magnitude_mps2, uint32_t now_us, uint32_t& high_accel_since_us) {
    if (accel_magnitude_mps2 < kBoostAccelThresholdMps2) {
        high_accel_since_us = 0;  // streak broken — require a fresh sustained run
        return false;
    }
    if (high_accel_since_us == 0) {
        high_accel_since_us = now_us;  // streak just started; not sustained yet
        return false;
    }
    return (now_us - high_accel_since_us) >= kBoostSustainUs;
}

bool ShouldCoast(float accel_magnitude_mps2, uint32_t now_us, uint32_t& low_accel_since_us) {
    if (accel_magnitude_mps2 > kCoastAccelThresholdMps2) {
        low_accel_since_us = 0;
        return false;
    }
    if (low_accel_since_us == 0) {
        low_accel_since_us = now_us;
        return false;
    }
    return (now_us - low_accel_since_us) >= kCoastSustainUs;
}

bool ShouldReachApogee(float velocity_mps, uint32_t now_us, uint32_t& negative_velocity_since_us) {
    if (velocity_mps >= -kApogeeVelocityDeadbandMps) {
        negative_velocity_since_us = 0;
        return false;
    }
    if (negative_velocity_since_us == 0) {
        negative_velocity_since_us = now_us;
        return false;
    }
    return (now_us - negative_velocity_since_us) >= kApogeeSustainUs;
}

bool ShouldDeploy(FlightState current_state, bool already_deployed) {
    return current_state == FlightState::APOGEE && !already_deployed;
}

bool ShouldLand(float altitude_m, float velocity_mps, uint32_t now_us, uint32_t& near_zero_since_us) {
    bool altitude_near_pad  = std::fabs(altitude_m) < kLandedAltitudeThresholdM;
    bool velocity_near_zero = std::fabs(velocity_mps) < kLandedVelocityThresholdMps;
    if (!(altitude_near_pad && velocity_near_zero)) {
        near_zero_since_us = 0;
        return false;
    }
    if (near_zero_since_us == 0) {
        near_zero_since_us = now_us;
        return false;
    }
    return (now_us - near_zero_since_us) >= kLandedSustainUs;
}

// ---------------------------------------------------------------------

FlightController::FlightController(IBarometer& baro, IImu& imu, IGps& gps,
                                   IClock& clock, ILogger& logger, IPyro& pyro)
    : baro_(baro), imu_(imu), gps_(gps), clock_(clock), logger_(logger), pyro_(pyro) {}

void FlightController::updatePlaceholderEstimate(const BaroSample& baro) {
    if (!baro.valid) {
        return;  // hold the last altitude_m_/velocity_mps_ on a bad reading
    }

    if (!pad_pressure_captured_) {
        // The first valid baro sample becomes the pad reference, so
        // altitude_m_ reads ~0 at the pad and rises during flight without
        // needing a separate ground-level calibration step — this also
        // gives ShouldLand() a meaningful "back near the ground" check.
        pad_pressure_pa_ = baro.pressure_pa;
        pad_pressure_captured_ = true;
    }

    // Barometric (International Standard Atmosphere) formula, referenced
    // to pad pressure rather than a fixed sea-level constant so this
    // works at any launch-site elevation with no extra calibration input.
    float new_altitude_m =
        44330.0f * (1.0f - std::pow(baro.pressure_pa / pad_pressure_pa_, 1.0f / 5.255f));

    if (have_prev_altitude_) {
        uint32_t dt_us = baro.t_us - prev_altitude_t_us_;
        if (dt_us > 0) {
            float dt_s = static_cast<float>(dt_us) * 1.0e-6f;
            velocity_mps_ = (new_altitude_m - prev_altitude_m_) / dt_s;
        }
        // dt_us == 0 (duplicate timestamp): keep the previous velocity_mps_
        // rather than dividing by zero.
    }

    altitude_m_ = new_altitude_m;
    prev_altitude_m_ = new_altitude_m;
    prev_altitude_t_us_ = baro.t_us;
    have_prev_altitude_ = true;
}

void FlightController::logTransition(FlightState from, FlightState to) {
    char line[96];
    snprintf(line, sizeof(line), "%lu,TRANSITION,%s,%s",
             static_cast<unsigned long>(clock_.now_us()), to_string(from), to_string(to));
    logger_.write_line(line);
}

void FlightController::step(bool arm_switch_closed) {
    BaroSample baro{};
    ImuSample  imu{};
    baro_.read(baro);
    imu_.read(imu);
    // GPS is polled at full rate but only produces new fixes at ~10 Hz;
    // the driver returns its latest sample.
    GpsSample gps{};
    gps_.read(gps);

    updatePlaceholderEstimate(baro);

    float accel_magnitude_mps2 = std::sqrt(imu.accel_mps2[0] * imu.accel_mps2[0] +
                                            imu.accel_mps2[1] * imu.accel_mps2[1] +
                                            imu.accel_mps2[2] * imu.accel_mps2[2]);
    uint32_t now_us = clock_.now_us();

    FlightState next_state = state_;
    switch (state_) {
        case FlightState::PAD:
            if (ShouldArm(arm_switch_closed)) {
                next_state = FlightState::ARMED;
            }
            break;

        case FlightState::ARMED:
            if (ShouldBoost(accel_magnitude_mps2, now_us, high_accel_since_us_)) {
                next_state = FlightState::BOOST;
            }
            break;

        case FlightState::BOOST:
            if (ShouldCoast(accel_magnitude_mps2, now_us, low_accel_since_us_)) {
                next_state = FlightState::COAST;
            }
            break;

        case FlightState::COAST:
            if (ShouldReachApogee(velocity_mps_, now_us, negative_velocity_since_us_)) {
                next_state = FlightState::APOGEE;
            }
            break;

        case FlightState::APOGEE:
            // Trigger condition and pyro-fire action are deliberately two
            // separate steps (see ShouldDeploy()'s doc comment in flight.h).
            if (ShouldDeploy(state_, deployed_)) {
                pyro_.fire(pyro_channel_);
                deployed_ = true;
                char deploy_line[64];
                snprintf(deploy_line, sizeof(deploy_line), "%lu,DEPLOY,channel=%u",
                          static_cast<unsigned long>(now_us), static_cast<unsigned>(pyro_channel_));
                logger_.write_line(deploy_line);
                next_state = FlightState::DESCENT;
            }
            break;

        case FlightState::DESCENT:
            if (ShouldLand(altitude_m_, velocity_mps_, now_us, near_zero_since_us_)) {
                next_state = FlightState::LANDED;
            }
            break;

        case FlightState::LANDED:
            break;  // terminal state
    }

    if (next_state != state_) {
        logTransition(state_, next_state);
        state_ = next_state;
    }

    char line[192];
    snprintf(line, sizeof(line), "%lu,%s,%.2f,%.2f,%.3f,%.3f,%.3f,%d,%.2f,%.2f",
             static_cast<unsigned long>(clock_.now_us()),
             to_string(state_),
             static_cast<double>(baro.pressure_pa),
             static_cast<double>(baro.temperature_c),
             static_cast<double>(imu.accel_mps2[0]),
             static_cast<double>(imu.accel_mps2[1]),
             static_cast<double>(imu.accel_mps2[2]),
             gps.fix ? gps.num_sats : 0,
             static_cast<double>(altitude_m_),
             static_cast<double>(velocity_mps_));
    logger_.write_line(line);
}

}  // namespace daedalus

// flight.h — top-level flight logic for Daedalus.
//
// This file and everything else in lib/flight/ is PLATFORM-FREE:
// standard C++17 only, hardware reached exclusively through the HAL
// interfaces. This is the code that compiles unchanged for both the
// Teensy and the SITL desktop harness.
//
// Dependency injection happens at the composition root (src/main.cpp
// for flight, sitl/sim/main.cpp for simulation): whoever owns main()
// constructs the concrete sensors and hands them in by reference.
// FlightController never knows or cares which world it is in.

#pragma once
#include "../hal/hal.h"

namespace daedalus {

// Flight state machine states, per project brief Phase 3.
enum class FlightState : uint8_t {
    PAD,
    ARMED,
    BOOST,
    COAST,
    APOGEE,
    DESCENT,
    LANDED,
};

const char* to_string(FlightState s);

// ---- Transition conditions ----------------------------------------------
// Each function is a pure predicate over plain values, plus (where a
// transition must be *sustained* rather than a one-sample blip) explicit,
// caller-owned persisted state passed by reference. None of them read a
// clock, sleep, or loop internally — "sustained for N ticks/seconds" is
// implemented by comparing the current IClock timestamp against a
// remembered start-of-streak timestamp, which is what lets these be
// called once per tick from FlightController::step() with no blocking
// anywhere. Keeping them as free functions over plain arguments (rather
// than methods reaching into FlightController's private sensor
// references) is what makes each one independently testable and
// independently explainable on its own.

// PAD -> ARMED: direct pass-through of an external arm signal.
//
// There is no arm-switch HAL interface in lib/hal/hal.h today, and this
// task is scoped to not add one without flagging why (see
// OVERNIGHT_QUESTIONS.md) — so the arm signal is a plain bool that
// whoever owns the composition root (src/main.cpp reading a real GPIO
// pin on hardware; a SITL scenario script in tests) hands to
// FlightController::step() every tick, the same way a clock or logger
// would be passed if this were a constructor argument instead.
bool ShouldArm(bool arm_switch_closed);

// ARMED -> BOOST: accelerometer magnitude must stay at or above
// kBoostAccelThresholdMps2 for at least kBoostSustainUs microseconds
// continuously. A single noisy sample crossing the threshold (e.g. the
// rocket being handled on the pad) must not trigger this.
// `high_accel_since_us` is the caller's persisted "when did the current
// qualifying streak start" state — 0 means "not currently in a streak".
bool ShouldBoost(float accel_magnitude_mps2, uint32_t now_us, uint32_t& high_accel_since_us);

// BOOST -> COAST: motor burnout. An accelerometer measures specific
// force, not gravity, so unpowered flight (coast) reads close to 0 m/s^2
// (only aerodynamic drag) — not 1 g like sitting stationary on a bench.
// This uses a deliberately different threshold from ShouldBoost (not
// just its inverse) so the two conditions don't chatter back and forth
// around one shared value; same sustained-duration pattern otherwise.
bool ShouldCoast(float accel_magnitude_mps2, uint32_t now_us, uint32_t& low_accel_since_us);

// COAST -> APOGEE: vertical velocity must sit below a small negative
// deadband continuously for kApogeeSustainUs microseconds. `velocity_mps`
// comes from a placeholder derivative-of-baro-altitude estimator until
// Task 5's complementary filter replaces it (see
// FlightController::step()) — a single-sample derivative at 100 Hz turns
// out to be extremely noise-sensitive (a sub-Pascal pressure wobble
// implies a multi-m/s instantaneous "velocity"), so — same as
// ShouldBoost/ShouldCoast — this needs a sustained check, not a single-
// sample sign flip, or sensor noise right at the real peak would trigger
// it early. Same sustained-duration pattern as ShouldBoost/ShouldCoast.
bool ShouldReachApogee(float velocity_mps, uint32_t now_us, uint32_t& negative_velocity_since_us);

// APOGEE -> DESCENT: trigger condition ONLY. Firing the pyro channel is
// a separate, explicit call the caller makes after this returns true
// (see FlightController::step()), so "should we deploy" and "actually
// fire hardware" can never be the same line of code.
bool ShouldDeploy(FlightState current_state, bool already_deployed);

// DESCENT -> LANDED: both vertical velocity AND altitude (relative to
// the pad-altitude reference captured once while on the pad) must sit
// within their respective near-zero bands continuously for
// kLandedSustainUs microseconds. Requiring *both* is what keeps a single
// bumpy-descent sample (a swinging-under-parachute altitude blip, say)
// from falsely landing the vehicle mid-descent.
bool ShouldLand(float altitude_m, float velocity_mps, uint32_t now_us, uint32_t& near_zero_since_us);

class FlightController {
public:
    FlightController(IBarometer& baro, IImu& imu, IGps& gps,
                     IClock& clock, ILogger& logger, IPyro& pyro);

    // Called at 100 Hz by the owner of the loop. Reads sensors, updates
    // the placeholder altitude/velocity estimate, evaluates exactly one
    // transition condition for the current state, and logs. `arm_switch_closed`
    // is this tick's raw arm-signal reading — see ShouldArm() above for why
    // it's a parameter instead of a HAL type.
    void step(bool arm_switch_closed);

    FlightState state() const { return state_; }

private:
    // Recomputes altitude_m_/velocity_mps_ from the latest baro sample.
    // TEMPORARY (Task 4 placeholder): a simple backward-difference
    // derivative of barometric altitude. Task 5 replaces this with a
    // complementary filter that also fuses IMU accel — when that lands,
    // only this one function's body changes; every transition condition
    // above keeps consuming altitude_m_/velocity_mps_ exactly as it does
    // today.
    void updatePlaceholderEstimate(const BaroSample& baro);

    void logTransition(FlightState from, FlightState to);

    IBarometer& baro_;
    IImu&       imu_;
    IGps&       gps_;
    IClock&     clock_;
    ILogger&    logger_;
    IPyro&      pyro_;

    FlightState state_ = FlightState::PAD;

    // Placeholder altitude/velocity estimator state (Task 4 -> replaced
    // by Task 5's complementary filter; see updatePlaceholderEstimate()).
    bool  pad_pressure_captured_ = false;
    float pad_pressure_pa_       = 0.0f;
    bool  have_prev_altitude_    = false;
    float prev_altitude_m_       = 0.0f;
    uint32_t prev_altitude_t_us_ = 0;
    float altitude_m_            = 0.0f;
    float velocity_mps_          = 0.0f;

    // Persisted "streak start" timestamps for the sustained-condition
    // transitions above (0 == not currently in a qualifying streak).
    uint32_t high_accel_since_us_       = 0;
    uint32_t low_accel_since_us_        = 0;
    uint32_t negative_velocity_since_us_ = 0;
    uint32_t near_zero_since_us_        = 0;

    bool    deployed_      = false;
    uint8_t pyro_channel_  = 0;  // recovery deployment channel
};

}  // namespace daedalus

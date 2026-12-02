// Standalone tuning tool — NOT part of sitl/Makefile or the pytest suite
// (compile and run it directly, e.g.
//   g++ -std=c++17 -O2 -Ilib/hal -o /tmp/alpha_tune sitl/alpha_tuning_experiment.cpp lib/flight/complementary_filter.cpp
// from the repo root). Kept in the repo, not deleted, so the
// ComplementaryFilter alpha defaults (complementary_filter.h) can be
// reproduced or re-tuned later — e.g. once real hardware calibration
// gives actual accelerometer bias / barometer noise figures to tune
// against instead of the plausible placeholder values below.
//
// Compares ComplementaryFilter alpha pairs against the same synthetic
// boost+coast+descent trajectory sitl/tests/test_complementary_filter.py
// uses, but with a small accelerometer bias and barometer sample noise
// added — without those, every alpha pair tracks a perfect noiseless
// trajectory almost exactly, which can't distinguish one choice from
// another (see complementary_filter.h's comment on the chosen values).
#include "../lib/flight/complementary_filter.h"
#include <cstdio>
#include <cmath>
#include <random>

using namespace daedalus;

// Realistic imperfections a perfect synthetic trajectory doesn't have:
// a small constant accelerometer bias (the real-world reason IMU-only
// dead reckoning drifts over time) and barometer sample noise (the real-
// world reason the raw baro derivative is unusable on its own — see
// flight.cpp's ShouldReachApogee comment). Without these, every alpha
// pair tracks the noiseless/bias-free trajectory almost perfectly and
// the experiment can't show the actual tradeoff alpha exists to balance.
constexpr double kAccelBiasMps2 = 0.15;   // plausible small IMU bias
constexpr double kBaroNoiseStdDevPa = 3.0;  // plausible barometer noise floor
std::mt19937 rng(42);  // fixed seed: reproducible across trials

constexpr double G = 9.80665;
constexpr double PAD_PRESSURE_PA = 101325.0;
constexpr double TICK_S = 0.01;
constexpr double NET_BOOST_ACCEL = 30.0;
constexpr double BOOST_DURATION_S = 1.0;
constexpr double TOTAL_DURATION_S = 7.5;

void trueKinematics(double t, double& h, double& v) {
    if (t <= BOOST_DURATION_S) {
        v = NET_BOOST_ACCEL * t;
        h = 0.5 * NET_BOOST_ACCEL * t * t;
    } else {
        double v1 = NET_BOOST_ACCEL * BOOST_DURATION_S;
        double h1 = 0.5 * NET_BOOST_ACCEL * BOOST_DURATION_S * BOOST_DURATION_S;
        double tau = t - BOOST_DURATION_S;
        v = v1 - G * tau;
        h = h1 + v1 * tau - 0.5 * G * tau * tau;
    }
}

double pressureForAltitude(double h) {
    return PAD_PRESSURE_PA * std::pow(1.0 - h / 44330.0, 5.255);
}

void runTrial(float alpha_v, float alpha_a) {
    ComplementaryFilter filter(alpha_v, alpha_a);
    uint32_t now_us = 0;
    double max_alt_err = 0, max_vel_err = 0, apogee_true = 0, apogee_logged = 0;

    std::normal_distribution<double> baro_noise(0.0, kBaroNoiseStdDevPa);
    rng.seed(42);  // same noise sequence for every alpha trial — isolates
                    // alpha's effect rather than comparing against different noise draws

    int total_ticks = static_cast<int>(TOTAL_DURATION_S / TICK_S);
    for (int tick = 0; tick < total_ticks; ++tick) {
        double t = tick * TICK_S;
        double true_h, true_v;
        trueKinematics(t, true_h, true_v);

        BaroSample baro{};
        baro.pressure_pa = static_cast<float>(pressureForAltitude(true_h) + baro_noise(rng));
        baro.valid = true;
        ImuSample imu{};
        double true_accel_reading = (t <= BOOST_DURATION_S ? NET_BOOST_ACCEL + G : 0.0);
        imu.accel_mps2[2] = static_cast<float>(true_accel_reading + kAccelBiasMps2);
        imu.valid = true;

        now_us += 10000;
        filter.update(baro, imu, now_us);

        double alt_err = std::fabs(filter.altitude_m() - true_h);
        double vel_err = std::fabs(filter.velocity_mps() - true_v);
        if (alt_err > max_alt_err) max_alt_err = alt_err;
        if (vel_err > max_vel_err) max_vel_err = vel_err;
        if (true_h > apogee_true) apogee_true = true_h;
        if (filter.altitude_m() > apogee_logged) apogee_logged = filter.altitude_m();

        if (tick == total_ticks - 1) {
            std::printf("alpha_v=%.3f alpha_a=%.3f  max_alt_err=%6.3f m  max_vel_err=%5.3f m/s  "
                        "apogee_err=%6.3f m  final_alt_err=%6.3f m (bias-driven drift indicator)\n",
                        alpha_v, alpha_a, max_alt_err, max_vel_err,
                        std::fabs(apogee_logged - apogee_true), alt_err);
        }
    }
}

int main() {
    std::printf("True apogee altitude for reference: computing...\n");
    double true_apogee = 0;
    for (int tick = 0; tick < static_cast<int>(TOTAL_DURATION_S / TICK_S); ++tick) {
        double h, v;
        trueKinematics(tick * TICK_S, h, v);
        if (h > true_apogee) true_apogee = h;
    }
    std::printf("true_apogee=%.3f m\n\n", true_apogee);

    runTrial(0.90f, 0.90f);
    runTrial(0.95f, 0.95f);
    runTrial(0.96f, 0.96f);
    runTrial(0.97f, 0.97f);
    runTrial(0.975f, 0.975f);
    runTrial(0.98f, 0.96f);
    runTrial(0.98f, 0.97f);
    runTrial(0.98f, 0.98f);
    runTrial(0.98f, 0.99f);
    runTrial(0.985f, 0.98f);
    runTrial(0.99f, 0.97f);
    runTrial(0.99f, 0.98f);
    runTrial(0.99f, 0.99f);
    runTrial(0.995f, 0.998f);
    runTrial(0.999f, 0.999f);
    runTrial(0.999f, 0.9999f);
    return 0;
}

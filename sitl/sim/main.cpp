// sitl/sim/main.cpp — desktop SITL (Software-In-The-Loop) composition
// root. Mirrors src/main.cpp's role on the Teensy: this is the only file
// that knows which concrete sensors are in play. It builds simulated
// HAL implementations, wires them into the same FlightController that
// runs on real hardware, and drives the 100 Hz tick loop — except here
// "100 Hz" is simulated time (SimClock), stepped as fast as the desktop
// CPU allows, not real wall-clock seconds.
//
// Two modes, selected by argv[1]:
//   (no argument)     Task 1's original "hello sim" smoke test: 200
//                     ticks, a fixed sea-level/1g/unarmed fixture, never
//                     transitions out of PAD. Exists so Task 1's pytest
//                     assertions keep working unchanged.
//   <scenario.csv>    Runs a scripted sensor sequence for scenario tests
//                     (Task 4/5's SITL suite) — see the format comment
//                     above parseScenario() below. This is deliberately
//                     the same "read per-tick values from a CSV" shape
//                     sitl/README.md already earmarks for eventual
//                     OpenRocket trajectory replay, just without any
//                     OpenRocket-specific parsing yet (out of scope here).

#include "../../lib/flight/flight.h"
#include "sim_barometer.h"
#include "sim_clock.h"
#include "sim_gps.h"
#include "sim_imu.h"
#include "sim_logger.h"
#include "sim_pyro.h"

#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr uint32_t kLoopPeriodUs = 10000;  // 100 Hz, matching src/main.cpp
constexpr uint32_t kSmokeTestTicks = 200;  // Task 1's original fixed-length run

// One scripted breakpoint. `arm` is a step function (holds from one row
// to the next — a switch has no in-between state); `accel_z_mps2` and
// `pressure_pa` are linearly interpolated between consecutive rows, so a
// scenario can specify just the key breakpoints of a flight profile
// (liftoff, burnout, apogee, touchdown) and still get a smooth,
// physically plausible trajectory rather than a staircase — which
// matters here because the placeholder velocity estimate is a tick-to-
// tick derivative of pressure-derived altitude, and a real derivative of
// a staircase is a spike-then-nothing, not a usable climb/descent rate.
struct ScenarioRow {
    uint32_t tick;
    bool     arm;
    float    accel_z_mps2;
    float    pressure_pa;
    bool     baro_valid = true;  // optional column — see format comment below
    bool     imu_valid  = true;  // optional column — see format comment below
};

// Scenario CSV format:
//   ticks=<total simulated ticks to run>
//   tick,arm,accel_z_mps2,pressure_pa      <- header, ignored
//   0,0,9.81,101325                        <- data rows, tick-ascending,
//   50,1,9.81,101325                          first row must be tick 0
//   150,1,35.0,101325
//   ...
// `accel_z_mps2` drives the body-frame Z axis of SimImu (X/Y left at 0 —
// sufficient for the state machine's accel-magnitude threshold checks;
// this is scenario-test scaffolding, not a 3-axis dynamics simulator).
// `pressure_pa` drives SimBarometer directly (temperature_c held fixed).
//
// Two more OPTIONAL trailing columns, baro_valid,imu_valid (0/1, default
// 1 if the row omits them — existing 4-column scenarios, e.g. Task 4's,
// keep working unchanged): step-held like `arm` rather than interpolated
// like accel/pressure, since validity is a discrete flag, not a
// continuous quantity. This is what lets Task 5's degraded-sensor test
// script a barometer/IMU dropout, and is the same mechanism Phase 5's
// fault-injection scenarios will eventually use (see hal.h's comment on
// why every read() returns a `valid` flag in the first place).
bool parseScenario(const std::string& path, std::vector<ScenarioRow>& rows_out,
                    uint32_t& total_ticks_out) {
    std::ifstream file(path);
    if (!file.is_open()) {
        std::fprintf(stderr, "SITL_ERROR could not open scenario file: %s\n", path.c_str());
        return false;
    }

    std::string line;
    if (!std::getline(file, line) || line.rfind("ticks=", 0) != 0) {
        std::fprintf(stderr, "SITL_ERROR scenario file must start with 'ticks=<N>'\n");
        return false;
    }
    total_ticks_out = static_cast<uint32_t>(std::stoul(line.substr(6)));

    if (!std::getline(file, line)) {
        std::fprintf(stderr, "SITL_ERROR scenario file missing header row\n");
        return false;
    }
    // line is the "tick,arm,accel_z_mps2,pressure_pa[,baro_valid,imu_valid]"
    // header — intentionally discarded.

    while (std::getline(file, line)) {
        if (line.empty()) continue;
        std::istringstream ss(line);
        std::string field;
        ScenarioRow row{};

        if (!std::getline(ss, field, ',')) continue;
        row.tick = static_cast<uint32_t>(std::stoul(field));
        if (!std::getline(ss, field, ',')) continue;
        row.arm = (std::stoi(field) != 0);
        if (!std::getline(ss, field, ',')) continue;
        row.accel_z_mps2 = std::stof(field);
        if (!std::getline(ss, field, ',')) continue;
        row.pressure_pa = std::stof(field);
        // Optional: absent entirely on a 4-column row, in which case
        // ScenarioRow's default member initializers (true) already apply.
        if (std::getline(ss, field, ',')) {
            row.baro_valid = (std::stoi(field) != 0);
        }
        if (std::getline(ss, field, ',')) {
            row.imu_valid = (std::stoi(field) != 0);
        }

        rows_out.push_back(row);
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    using namespace daedalus;

    std::vector<ScenarioRow> rows;
    uint32_t total_ticks = kSmokeTestTicks;

    if (argc > 1) {
        if (!parseScenario(argv[1], rows, total_ticks)) {
            return 1;
        }
    } else {
        // Task 1's original fixed fixture: unarmed, sea-level, 1 g on the
        // pad, for the whole run.
        rows.push_back({0, false, 9.81f, 101325.0f});
    }

    SimBarometer baro;
    SimImu imu;
    SimGps gps;
    SimClock clock;
    SimLogger logger;
    SimPyro pyro;

    std::printf("SIM_PYRO_CONTINUITY channel=0 ok=%d\n", pyro.continuity(0) ? 1 : 0);

    FlightController flight(baro, imu, gps, clock, logger, pyro);

    size_t seg = 0;  // rows[seg]..rows[seg+1] brackets the current tick

    for (uint32_t tick = 0; tick < total_ticks; ++tick) {
        while (seg + 1 < rows.size() && rows[seg + 1].tick <= tick) {
            ++seg;
        }

        bool arm = rows[seg].arm;
        bool baro_valid = rows[seg].baro_valid;  // step-held, not interpolated
        bool imu_valid  = rows[seg].imu_valid;   // step-held, not interpolated
        float accel_z_mps2;
        float pressure_pa;
        if (seg + 1 < rows.size()) {
            uint32_t t0 = rows[seg].tick;
            uint32_t t1 = rows[seg + 1].tick;
            float frac = (t1 > t0) ? static_cast<float>(tick - t0) / static_cast<float>(t1 - t0)
                                    : 0.0f;
            accel_z_mps2 = rows[seg].accel_z_mps2 +
                           (rows[seg + 1].accel_z_mps2 - rows[seg].accel_z_mps2) * frac;
            pressure_pa = rows[seg].pressure_pa +
                          (rows[seg + 1].pressure_pa - rows[seg].pressure_pa) * frac;
        } else {
            // Past the last row: hold its values flat for the remainder of the run.
            accel_z_mps2 = rows[seg].accel_z_mps2;
            pressure_pa = rows[seg].pressure_pa;
        }

        clock.advance_us(kLoopPeriodUs);

        BaroSample baro_sample;
        baro_sample.pressure_pa = pressure_pa;
        baro_sample.temperature_c = 15.0f;  // fixed; not exercised by the state machine
        baro_sample.t_us = clock.now_us();
        baro_sample.valid = baro_valid;
        baro.set_sample(baro_sample);

        ImuSample imu_sample;
        imu_sample.accel_mps2[2] = accel_z_mps2;
        imu_sample.t_us = clock.now_us();
        imu_sample.valid = imu_valid;
        imu.set_sample(imu_sample);

        flight.step(arm);
    }

    std::printf("SITL_SMOKE_OK ticks=%u lines_logged=%u final_state=%s pyro_fires=%u\n",
                total_ticks, logger.lines_written(), to_string(flight.state()),
                pyro.fire_count());
    return 0;
}

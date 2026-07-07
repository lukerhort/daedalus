// sitl/sim/main.cpp — desktop SITL (Software-In-The-Loop) composition
// root. Mirrors src/main.cpp's role on the Teensy: this is the only file
// that knows which concrete sensors are in play. It builds simulated
// HAL implementations, wires them into the same FlightController that
// runs on real hardware, and drives the 100 Hz tick loop — except here
// "100 Hz" is simulated time (SimClock), stepped as fast as the desktop
// CPU allows, not real wall-clock seconds.
//
// This file is the Task 1 "hello sim" smoke test: it proves flight logic
// (lib/flight) plus the HAL boundary (lib/hal) compile and run correctly
// with zero hardware and zero PlatformIO involved, using a completely
// separate toolchain (this plain Makefile) from the Teensy build.

#include "../../lib/flight/flight.h"
#include "sim_barometer.h"
#include "sim_clock.h"
#include "sim_gps.h"
#include "sim_imu.h"
#include "sim_logger.h"
#include "sim_pyro.h"

#include <cstdio>

namespace {
constexpr uint32_t kLoopPeriodUs = 10000;  // 100 Hz, matching src/main.cpp
constexpr uint32_t kSmokeTestTicks = 200;  // 2 simulated seconds
}  // namespace

int main() {
    using namespace daedalus;

    SimBarometer baro;
    SimImu imu;
    SimGps gps;
    SimClock clock;
    SimLogger logger;
    SimPyro pyro;  // not yet wired into FlightController (Task 4); built
                   // here to prove it links against IPyro correctly.

    // Exercise the pyro interface once so a smoke-test reader can see it
    // is live, without ever calling fire() (that's Task 4's job, driven
    // by a real flight decision, not this proof-of-life loop).
    std::printf("SIM_PYRO_CONTINUITY channel=0 ok=%d\n", pyro.continuity(0) ? 1 : 0);

    FlightController flight(baro, imu, gps, clock, logger);

    for (uint32_t tick = 0; tick < kSmokeTestTicks; ++tick) {
        clock.advance_us(kLoopPeriodUs);
        flight.step();
    }

    std::printf("SITL_SMOKE_OK ticks=%u lines_logged=%u final_state=%s\n",
                kSmokeTestTicks, logger.lines_written(), to_string(flight.state()));
    return 0;
}

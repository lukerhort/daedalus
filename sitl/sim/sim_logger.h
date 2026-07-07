// sim_logger.h — ILogger implementation for SITL.
//
// Real hardware will eventually log to SD/flash (Phase 7). For SITL, the
// simplest thing that lets a pytest test "assert on its output" (per the
// Task 1 brief) is to print every line straight to stdout: the compiled
// binary's stdout becomes the regression suite's data source, no file
// I/O or extra plumbing needed.

#pragma once
#include "../../lib/hal/hal.h"
#include <cstdio>

namespace daedalus {

class SimLogger : public ILogger {
public:
    bool write_line(const char* line) override {
        std::printf("%s\n", line);
        ++lines_written_;
        return true;
    }

    void flush() override { std::fflush(stdout); }

    // Test/harness hook — lets sitl/sim/main.cpp print a final summary
    // (e.g. "wrote N lines") without keeping its own separate counter.
    uint32_t lines_written() const { return lines_written_; }

private:
    uint32_t lines_written_ = 0;
};

}  // namespace daedalus

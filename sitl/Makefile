# sitl/Makefile — desktop SITL (Software-In-The-Loop) build.
#
# Deliberately a plain Makefile, not a PlatformIO environment: PlatformIO
# environments all share one toolchain-discovery mechanism, which makes it
# easy for an Arduino header to sneak into "platform-free" code without
# anyone noticing. A completely separate build tool, invoked from a
# completely separate directory, is what makes the HAL boundary a build
# failure instead of a code-review nitpick if it's ever violated.
#
# Usage (from repo root):
#   make -C sitl        # build sitl/build/daedalus_sitl(.exe)
#   make -C sitl test   # build, then run the smoke-test binary once
#   make -C sitl clean

CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2

# lib/flight/flight.h pulls in ../hal/hal.h via a relative include, so no
# -I flags are strictly required for that; these are here so any file
# that later prefers a non-relative include still resolves cleanly.
INCLUDES := -I../lib/hal -I../lib/flight

SRCS := ../lib/flight/flight.cpp ../lib/flight/complementary_filter.cpp sim/main.cpp
BUILD_DIR := build

# MinGW/Windows g++ requires the .exe suffix to produce a runnable binary.
ifeq ($(OS),Windows_NT)
    EXE_EXT := .exe
else
    EXE_EXT :=
endif

TARGET := $(BUILD_DIR)/daedalus_sitl$(EXE_EXT)

.PHONY: all clean test

all: $(TARGET)

$(TARGET): $(SRCS) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(SRCS) -o $(TARGET)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

clean:
	rm -rf $(BUILD_DIR)

test: all
	$(TARGET)

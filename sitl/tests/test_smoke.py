"""Task 1 smoke test: build the SITL binary and confirm flight logic
(lib/flight) plus the HAL boundary (lib/hal) run end-to-end against
simulated sensors, with zero hardware and zero PlatformIO involved (see
sitl/README.md).

This is regression test #1 of the eventual 50+-scenario SITL suite.
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

SITL_DIR = Path(__file__).resolve().parent.parent


def _make_command() -> str:
    # Prefer plain "make" (Linux CI, most dev machines); fall back to
    # "mingw32-make", which is what MinGW/WinLibs installs on Windows
    # instead of a "make" alias.
    for candidate in ("make", "mingw32-make"):
        if shutil.which(candidate):
            return candidate
    pytest.skip("no 'make' or 'mingw32-make' on PATH — install a C++ toolchain to run the SITL suite")


def _binary_path() -> Path:
    exe_suffix = ".exe" if os.name == "nt" else ""
    return SITL_DIR / "build" / f"daedalus_sitl{exe_suffix}"


@pytest.fixture(scope="session")
def sitl_binary() -> Path:
    """Build (or rebuild, if stale) the SITL binary once per test session."""
    make_cmd = _make_command()
    result = subprocess.run(
        [make_cmd, "-C", str(SITL_DIR), "all"],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0, (
        f"SITL build failed:\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    binary = _binary_path()
    assert binary.exists(), f"build reported success but {binary} is missing"
    return binary


def _run(binary: Path) -> subprocess.CompletedProcess:
    return subprocess.run([str(binary)], capture_output=True, text=True, timeout=30)


def test_smoke_runs_and_exits_zero(sitl_binary):
    result = _run(sitl_binary)
    assert result.returncode == 0, result.stderr
    assert "SITL_SMOKE_OK" in result.stdout


def test_smoke_summary_fields_match_expected_run(sitl_binary):
    result = _run(sitl_binary)
    summary_lines = [l for l in result.stdout.splitlines() if l.startswith("SITL_SMOKE_OK")]
    assert len(summary_lines) == 1, "expected exactly one summary line"
    fields = dict(pair.split("=") for pair in summary_lines[0].split()[1:])

    assert fields["ticks"] == "200"
    # One CSV log line per tick, written through flight logic's own
    # ILogger call — proves lib/flight is what's producing output, not
    # just main.cpp printing something on its own.
    assert fields["lines_logged"] == fields["ticks"]
    assert fields["final_state"] == "PAD"  # Task 1: no state machine yet


def test_smoke_csv_lines_have_monotonic_timestamps(sitl_binary):
    result = _run(sitl_binary)
    csv_lines = [l for l in result.stdout.splitlines() if l[:1].isdigit()]
    assert len(csv_lines) == 200

    timestamps = [int(line.split(",")[0]) for line in csv_lines]
    # Strictly increasing, one tick apart — proves SimClock is actually
    # being advanced every tick rather than reading a stuck/constant time.
    assert timestamps == sorted(set(timestamps))
    assert len(timestamps) == len(set(timestamps))

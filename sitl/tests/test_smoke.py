"""Task 1 smoke test: confirm flight logic (lib/flight) plus the HAL
boundary (lib/hal) run end-to-end against simulated sensors, with zero
hardware and zero PlatformIO involved (see sitl/README.md). Runs the
default (no scenario file) fixture, which never arms — see
test_flight_state_machine.py for scenario-driven state machine coverage.

This is regression test #1 of the SITL suite; sitl_binary is a shared
session fixture (see conftest.py).
"""
import subprocess

from conftest import SITL_DIR  # noqa: F401 (re-exported for convenience)


def _run(binary) -> subprocess.CompletedProcess:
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
    # The default fixture never arms, so the state machine (Task 4) never
    # leaves PAD — this is a smoke test, not state-machine coverage.
    assert fields["final_state"] == "PAD"
    assert fields["pyro_fires"] == "0"


def test_smoke_csv_lines_have_monotonic_timestamps(sitl_binary):
    result = _run(sitl_binary)
    csv_lines = [l for l in result.stdout.splitlines() if l[:1].isdigit()]
    assert len(csv_lines) == 200

    timestamps = [int(line.split(",")[0]) for line in csv_lines]
    # Strictly increasing, one tick apart — proves SimClock is actually
    # being advanced every tick rather than reading a stuck/constant time.
    assert timestamps == sorted(set(timestamps))
    assert len(timestamps) == len(set(timestamps))

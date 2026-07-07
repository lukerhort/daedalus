"""Task 4 scenario tests: feed scripted sensor sequences through the SITL
binary (see sitl/sim/main.cpp's scenario-CSV mode) and confirm
FlightController's state machine (lib/flight/flight.cpp) reaches the
right state, in the right order, at roughly the right simulated tick —
and, just as importantly, that it does NOT transition on the scenarios
that shouldn't trigger one.

Thresholds under test (lib/flight/flight.cpp, anonymous namespace):
  ARMED  -> BOOST:   accel >= 24.5 m/s^2 (2.5 g) sustained >= 100 ms
  BOOST  -> COAST:   accel <  2.0  m/s^2 (~0.2 g) sustained >= 50 ms
  COAST  -> APOGEE:  complementary-filter velocity < -0.5 m/s, sustained >= 50 ms
  APOGEE -> DESCENT: immediate (next tick), fires pyro channel 0 once
  DESCENT-> LANDED:  |altitude| < 3 m AND |velocity| < 0.5 m/s, sustained >= 2 s
"""
import subprocess
from pathlib import Path

PAD_PRESSURE_PA = 101325.0
REST_ACCEL_MPS2 = 9.81  # 1 g, sitting still


def _write_scenario(tmp_path: Path, name: str, ticks: int, rows: list[tuple]) -> Path:
    """rows: list of (tick, arm, accel_z_mps2, pressure_pa), tick-ascending, first tick 0."""
    lines = [f"ticks={ticks}", "tick,arm,accel_z_mps2,pressure_pa"]
    lines += [f"{t},{int(a)},{az},{p}" for t, a, az, p in rows]
    path = tmp_path / name
    path.write_text("\n".join(lines) + "\n")
    return path


def _run_scenario(sitl_binary: Path, scenario_path: Path) -> subprocess.CompletedProcess:
    return subprocess.run([str(sitl_binary), str(scenario_path)],
                           capture_output=True, text=True, timeout=30)


def _transitions(stdout: str) -> list[tuple[int, str, str]]:
    """Parse 'TICK,TRANSITION,FROM,TO' log lines into (tick, from, to) tuples, in order."""
    out = []
    for line in stdout.splitlines():
        parts = line.split(",")
        if len(parts) == 4 and parts[1] == "TRANSITION":
            out.append((int(parts[0]), parts[2], parts[3]))
    return out


def _summary_fields(stdout: str) -> dict:
    line = next(l for l in stdout.splitlines() if l.startswith("SITL_SMOKE_OK"))
    return dict(pair.split("=") for pair in line.split()[1:])


# ---------------------------------------------------------------------
# Happy path: a full, idealized flight through every state in order.
# ---------------------------------------------------------------------

def _full_flight_rows():
    return [
        (0,    False, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (50,   True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),   # PAD -> ARMED at t=0.5s
        (55,   True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),   # hold briefly before ignition
        (56,   True,  40.0,            PAD_PRESSURE_PA),   # ignition (steep ramp over 1 tick)
        (216,  True,  40.0,            90000.0),           # boost plateau: 1.6s @ 40 m/s^2, climbing
        (217,  True,  0.0,             89950.0),            # burnout (steep drop over 1 tick)
        (280,  True,  0.0,             87000.0),            # coast plateau continues climbing
        (400,  True,  0.0,             84500.0),           # near apogee (pressure minimum)
        (450,  True,  0.0,             85500.0),           # begins descending (pressure rising)
        (1400, True,  0.0,               101000.0),          # long descent under recovery
        (1650, True,  REST_ACCEL_MPS2,   PAD_PRESSURE_PA),   # touchdown: back to resting on the ground
        (2000, True,  REST_ACCEL_MPS2,   PAD_PRESSURE_PA),   # sits flat on the ground
    ]


def test_full_flight_reaches_every_state_in_order(tmp_path, sitl_binary):
    # Extra margin past the nominal touchdown tick (1650) so the filter
    # has time to settle within the LANDED thresholds AND hold there for
    # the full 2 s (200-tick) sustained window before the scenario ends.
    scenario = _write_scenario(tmp_path, "full_flight.csv", ticks=2400, rows=_full_flight_rows())
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    transitions = _transitions(result.stdout)
    observed_sequence = [to for _, _, to in transitions]
    assert observed_sequence == ["ARMED", "BOOST", "COAST", "APOGEE", "DESCENT", "LANDED"], (
        f"unexpected transition sequence: {transitions}\nfull stdout:\n{result.stdout}"
    )

    # Ticks must be strictly increasing (a real time-ordered flight).
    ticks = [t for t, _, _ in transitions]
    assert ticks == sorted(ticks)

    fields = _summary_fields(result.stdout)
    assert fields["final_state"] == "LANDED"
    assert fields["pyro_fires"] == "1"  # deployed exactly once


# ---------------------------------------------------------------------
# Negative tests: one "should NOT transition" scenario per transition.
# ---------------------------------------------------------------------

def test_brief_accel_spike_on_pad_does_not_arm_to_boost(tmp_path, sitl_binary):
    """A single jolt while ARMED (e.g. rough handling) that doesn't sustain
    for the full 100 ms must not be mistaken for motor ignition."""
    rows = [
        (0,  False, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (50, True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),   # PAD -> ARMED
        (60, True,  40.0,            PAD_PRESSURE_PA),   # brief spike...
        (65, True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),   # ...gone after 50 ms (< 100 ms sustain)
        (300, True, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
    ]
    scenario = _write_scenario(tmp_path, "brief_spike.csv", ticks=400, rows=rows)
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    transitions = _transitions(result.stdout)
    assert [to for _, _, to in transitions] == ["ARMED"], (
        f"expected only PAD->ARMED, got: {transitions}"
    )


def test_never_armed_never_boosts_even_under_sustained_accel(tmp_path, sitl_binary):
    """High sustained acceleration while still on PAD (never armed) must
    not fire the motor-detected transition — arming is a precondition."""
    rows = [
        (0,  False, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (50, False, 40.0,            PAD_PRESSURE_PA),  # sustained high accel, but never armed
        (300, False, 40.0,           PAD_PRESSURE_PA),
    ]
    scenario = _write_scenario(tmp_path, "never_armed.csv", ticks=400, rows=rows)
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr
    assert _transitions(result.stdout) == []

    fields = _summary_fields(result.stdout)
    assert fields["final_state"] == "PAD"


def test_brief_low_accel_dip_during_boost_does_not_trigger_coast(tmp_path, sitl_binary):
    """A momentary thrust dip (e.g. motor chuffing) that doesn't sustain
    for 50 ms must not be mistaken for burnout."""
    rows = [
        (0,   False, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (50,  True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (56,  True,  40.0,            PAD_PRESSURE_PA),
        (216, True,  40.0,            95000.0),   # sustained boost, reaches BOOST state
        (220, True,  0.0,             94900.0),   # brief dip...
        (222, True,  40.0,            94800.0),   # ...recovers after ~20ms (< 50ms sustain)
        (300, True,  40.0,            92000.0),
    ]
    scenario = _write_scenario(tmp_path, "brief_dip.csv", ticks=400, rows=rows)
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    transitions = _transitions(result.stdout)
    assert [to for _, _, to in transitions] == ["ARMED", "BOOST"], (
        f"expected to stop at BOOST (no false COAST), got: {transitions}"
    )


def test_noisy_near_zero_velocity_at_peak_does_not_falsely_reach_apogee(tmp_path, sitl_binary):
    """Pressure that wobbles very slightly right at the top of the climb
    (sensor noise) but keeps a net-positive climb must not trigger
    COAST -> APOGEE early — the deadband exists exactly for this."""
    rows = [
        (0,   False, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (50,  True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (56,  True,  40.0,            PAD_PRESSURE_PA),
        (216, True,  40.0,            90000.0),   # boost -> reaches BOOST
        (217, True,  0.0,             89950.0),
        (280, True,  0.0,             87000.0),   # burnout -> reaches COAST
        # Tiny wobble: pressure barely ticks up then keeps falling overall —
        # too small a velocity to cross the -0.5 m/s deadband.
        (285, True,  0.0,             86950.0),
        (290, True,  0.0,             87000.0),
        (295, True,  0.0,             86900.0),
        (350, True,  0.0,             86000.0),
    ]
    scenario = _write_scenario(tmp_path, "noisy_peak.csv", ticks=450, rows=rows)
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    transitions = _transitions(result.stdout)
    assert [to for _, _, to in transitions] == ["ARMED", "BOOST", "COAST"], (
        f"expected to stop at COAST (no false APOGEE from noise), got: {transitions}"
    )


def test_bumpy_descent_does_not_falsely_land(tmp_path, sitl_binary):
    """A momentary near-zero-velocity reading mid-descent (e.g. a
    parachute oscillation) that doesn't sustain for the full 2 s window
    must not be mistaken for touchdown."""
    rows = [
        (0,    False, REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (50,   True,  REST_ACCEL_MPS2, PAD_PRESSURE_PA),
        (56,   True,  40.0,            PAD_PRESSURE_PA),
        (216,  True,  40.0,            90000.0),
        (217,  True,  0.0,             89950.0),
        (280,  True,  0.0,             87000.0),
        (400,  True,  0.0,             84500.0),
        (450,  True,  0.0,             85500.0),   # -> reaches APOGEE/DESCENT
        (700,  True,  0.0,             95000.0),   # descending well
        # Momentary bounce: altitude/velocity look "landed" only briefly
        (720,  True,  0.0,             95050.0),
        (740,  True,  0.0,             95000.0),
        (760,  True,  0.0,             95300.0),   # resumes descending before 2s sustain elapses
        (1200, True,  0.0,             101325.0),  # actually reaches the ground later
    ]
    scenario = _write_scenario(tmp_path, "bumpy_descent.csv", ticks=1250, rows=rows)
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    transitions = _transitions(result.stdout)
    sequence = [to for _, _, to in transitions]
    assert "LANDED" not in sequence, (
        f"should not have landed yet (still descending at end of scenario): {transitions}"
    )
    assert sequence == ["ARMED", "BOOST", "COAST", "APOGEE", "DESCENT"]

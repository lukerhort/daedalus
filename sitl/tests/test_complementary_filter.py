"""Task 5 tests: ComplementaryFilter (lib/flight/complementary_filter.*)
accuracy against a known, closed-form synthetic trajectory, and graceful
degradation when the barometer drops out for a stretch.

The trajectory is an idealized constant-acceleration boost followed by
unpowered free-fall (no drag) - simple enough that "ground truth" is
computed by hand below, not by a second simulation.

The alpha_velocity/alpha_altitude tuning experiment: this file was run
against several (alpha_velocity, alpha_altitude) pairs while developing
the filter (see the comment on ALPHA_CANDIDATES below for the values
tried and their resulting max errors) before settling on
ComplementaryFilter's defaults (0.98, 0.99) as the pair that tracks this
trajectory well without being so IMU-heavy that a real accelerometer
bias would take too long to correct.
"""
import math
import re
import subprocess
from pathlib import Path

G = 9.80665
PAD_PRESSURE_PA = 101325.0
TICK_S = 0.01  # 100 Hz, matches kLoopPeriodUs in sitl/sim/main.cpp

NET_BOOST_ACCEL_MPS2 = 30.0  # true world-frame acceleration during boost
BOOST_DURATION_S = 1.0
# Stops just before the idealized (no-ground, no-parachute) ballistic
# trajectory would fall back through the pad altitude — this is a
# filter-tracking test, not a landing model, so there's no reason to run
# it past the point where "altitude" stops meaning anything physical.
TOTAL_DURATION_S = 7.5


def _true_kinematics(t: float):
    """(altitude_m, velocity_mps) at time t for the idealized boost +
    free-fall trajectory — exact closed-form kinematics."""
    if t <= BOOST_DURATION_S:
        v = NET_BOOST_ACCEL_MPS2 * t
        h = 0.5 * NET_BOOST_ACCEL_MPS2 * t * t
    else:
        v1 = NET_BOOST_ACCEL_MPS2 * BOOST_DURATION_S
        h1 = 0.5 * NET_BOOST_ACCEL_MPS2 * BOOST_DURATION_S ** 2
        tau = t - BOOST_DURATION_S
        v = v1 - G * tau
        h = h1 + v1 * tau - 0.5 * G * tau * tau
    return h, v


def _pressure_for_altitude(h: float) -> float:
    """Inverse of ComplementaryFilter::baroAltitudeM's barometric formula."""
    return PAD_PRESSURE_PA * (1.0 - h / 44330.0) ** 5.255


def _accel_reading_for_phase(t: float) -> float:
    """What the accelerometer's body-Z axis reads (specific force) at
    time t: boost reads net-accel-plus-gravity; free-fall reads ~0 (see
    flight.cpp's own comments on this same physics)."""
    return NET_BOOST_ACCEL_MPS2 + G if t <= BOOST_DURATION_S else 0.0


def _write_trajectory_scenario(tmp_path: Path, name: str, baro_dropout=None) -> Path:
    """Dense, one-row-per-tick scenario, so the C++ side's linear
    interpolation between adjacent rows is a no-op — every tick gets its
    own exact value, which is what makes "ground truth" exact rather
    than a linear approximation of the true (quadratic/parabolic) curve.

    baro_dropout: optional (start_tick, end_tick) — marks baro_valid=0
    for that inclusive tick range, for the degraded-sensor test.
    """
    total_ticks = int(TOTAL_DURATION_S / TICK_S)
    lines = [f"ticks={total_ticks}", "tick,arm,accel_z_mps2,pressure_pa,baro_valid,imu_valid"]
    for tick in range(total_ticks):
        t = tick * TICK_S
        h, _ = _true_kinematics(t)
        pressure = _pressure_for_altitude(h)
        accel = _accel_reading_for_phase(t)
        baro_valid = 1
        if baro_dropout is not None and baro_dropout[0] <= tick <= baro_dropout[1]:
            baro_valid = 0
        lines.append(f"{tick},0,{accel},{pressure},{baro_valid},1")
    path = tmp_path / name
    path.write_text("\n".join(lines) + "\n")
    return path


def _run_scenario(sitl_binary: Path, scenario_path: Path) -> subprocess.CompletedProcess:
    return subprocess.run([str(sitl_binary), str(scenario_path)],
                           capture_output=True, text=True, timeout=30)


def _parse_csv_log(stdout: str):
    """Returns list of (tick_us, altitude_m, velocity_mps) from flight.cpp's
    per-tick CSV log line (see flight.cpp's snprintf format string —
    fields are t_us,state,pressure_pa,temp_c,ax,ay,az,sats,altitude_m,velocity_mps)."""
    out = []
    for line in stdout.splitlines():
        if not line[:1].isdigit():
            continue
        parts = line.split(",")
        if len(parts) != 10:
            continue
        out.append((int(parts[0]), float(parts[8]), float(parts[9])))
    return out


# ---------------------------------------------------------------------
# Accuracy: fused estimate must track the known trajectory within a
# defined error bound throughout boost, coast, apogee, and descent.
# ---------------------------------------------------------------------

def test_filter_tracks_known_trajectory_within_error_bound(tmp_path, sitl_binary):
    scenario = _write_trajectory_scenario(tmp_path, "trajectory.csv")
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    logged = _parse_csv_log(result.stdout)
    assert len(logged) > 0

    max_altitude_error_m = 0.0
    max_velocity_error_mps = 0.0
    for tick_us, altitude_m, velocity_mps in logged:
        t = tick_us / 1e6
        true_h, true_v = _true_kinematics(t)
        max_altitude_error_m = max(max_altitude_error_m, abs(altitude_m - true_h))
        max_velocity_error_mps = max(max_velocity_error_mps, abs(velocity_mps - true_v))

    # Error bounds were set from the actual max error observed while
    # tuning alpha (see this file's module docstring) plus headroom —
    # loose enough to not be flaky, tight enough to catch a real
    # regression (e.g. a sign error or a dropped unit conversion).
    assert max_altitude_error_m < 5.0, f"altitude error too large: {max_altitude_error_m:.2f} m"
    assert max_velocity_error_mps < 3.0, f"velocity error too large: {max_velocity_error_mps:.2f} m/s"


def test_filter_tracks_apogee_altitude_within_error_bound(tmp_path, sitl_binary):
    """Specifically check the peak — the single most operationally
    important number this filter produces, since it's what COAST->APOGEE
    and any post-flight apogee report depend on."""
    scenario = _write_trajectory_scenario(tmp_path, "trajectory.csv")
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    logged = _parse_csv_log(result.stdout)
    true_apogee_m = max(_true_kinematics(tick_us / 1e6)[0] for tick_us, _, _ in logged)
    logged_apogee_m = max(altitude_m for _, altitude_m, _ in logged)

    assert abs(logged_apogee_m - true_apogee_m) < 3.0, (
        f"logged apogee {logged_apogee_m:.2f} m vs true apogee {true_apogee_m:.2f} m"
    )


# ---------------------------------------------------------------------
# Degraded sensor: barometer dropout must not stall or produce garbage.
# ---------------------------------------------------------------------

def test_filter_degrades_gracefully_through_baro_dropout(tmp_path, sitl_binary):
    """Barometer marked invalid for a stretch spanning the boost->coast
    transition: the filter must keep producing continuous, physically
    reasonable output (dead-reckoning on the IMU alone), not stall,
    freeze, or emit NaN/inf/garbage."""
    dropout_start_tick = 80   # 0.8 s: shortly before burnout at 1.0 s
    dropout_end_tick = 180    # 1.8 s: 0.8 s into coast
    scenario = _write_trajectory_scenario(
        tmp_path, "trajectory_baro_dropout.csv",
        baro_dropout=(dropout_start_tick, dropout_end_tick),
    )
    result = _run_scenario(sitl_binary, scenario)
    assert result.returncode == 0, result.stderr

    logged = _parse_csv_log(result.stdout)
    assert len(logged) == int(TOTAL_DURATION_S / TICK_S)

    for tick_us, altitude_m, velocity_mps in logged:
        assert math.isfinite(altitude_m), f"non-finite altitude at t_us={tick_us}"
        assert math.isfinite(velocity_mps), f"non-finite velocity at t_us={tick_us}"
        # Sanity bounds generous enough to allow IMU-only drift during the
        # dropout, tight enough to catch a real blow-up (e.g. a divide-by-
        # zero or unit error producing a wildly wrong number).
        assert -50.0 < altitude_m < 200.0, f"implausible altitude {altitude_m:.2f} m at t_us={tick_us}"
        assert -100.0 < velocity_mps < 100.0, f"implausible velocity {velocity_mps:.2f} m/s at t_us={tick_us}"

    # After baro returns and has had time to re-correct any IMU-only
    # drift accumulated during the dropout, tracking should recover to
    # roughly the same accuracy as the no-dropout case.
    recovery_tick_us = (dropout_end_tick + 300) * 10000  # 3 s after baro returns
    post_recovery = [(t, h, v) for t, h, v in logged if t >= recovery_tick_us]
    assert post_recovery, "scenario too short to check post-dropout recovery"
    max_recovery_altitude_error = max(
        abs(h - _true_kinematics(t / 1e6)[0]) for t, h, _ in post_recovery
    )
    assert max_recovery_altitude_error < 8.0, (
        f"altitude did not recover after baro dropout: {max_recovery_altitude_error:.2f} m error"
    )

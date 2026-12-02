# Overnight run summary — 2026-07-06

## Status: all 7 tasks completed

Nothing was skipped. Work landed as 8 commits on a new local branch,
**not pushed anywhere**, per the "leave version control actions to Luke"
instruction:

```
git log --oneline main..overnight/2026-07-06-hal-sitl-drivers
```

Branch: `overnight/2026-07-06-hal-sitl-drivers` (created off `main`).
Commits, in order: BMP384 driver (carried over from an earlier session,
committed here as its own checkpoint) → Task 1 (SITL skeleton) → Task 7
(battery stub) → Task 4 (state machine) → Task 2+3 (IMU/GPS drivers) →
Task 5 (complementary filter) → Task 6 (CI). Each is a self-contained,
buildable, test-passing checkpoint — `git log -p` on any one of them
should read cleanly on its own.

Everything below is either an open hardware/design question for you, or
an assumption made to keep moving that's worth a second look. None of
these blocked completion — they're flagged per the run's instructions,
not because anything is broken.

**Verification note**: PlatformIO (`teensy41`, `bmp384_bench`,
`icm20948_bench`, `neo_m9n_bench`) all build clean with zero warnings
from any new code. The SITL suite (`sitl/tests`, 12 tests) all pass. No
physical hardware is attached to this dev machine, so nothing here has
been run against a real sensor — see the per-driver notes below for
exactly what that leaves unverified.

**Environment change made on this machine**: no C++ compiler or pytest
was installed here at the start of this run. I installed a standalone
MinGW-w64 toolchain (WinLibs, via `winget install
BrechtSanders.WinLibs.POSIX.UCRT`) and `pytest` (via `pip install
pytest`) so the SITL Makefile build and pytest suite could actually run
and be verified locally rather than just written and hoped-for. Both
are reversible/uninstallable if you'd rather manage the toolchain
differently.

---

## Task 3 (GPS) — RESOLVED: rewritten for UART, per the IO Allocation spreadsheet

Update 2026-07-19: the original I2C/DDC assumption below was wrong. The
project's IO Allocation spreadsheet settles the real wiring — UART on
Serial2 (Teensy pin 7 = RX2, pin 8 = TX2) — and `NeoM9nDriver` has been
fully rewritten around `HardwareSerial`/NMEA 0183 (GGA sentences)
instead of `Wire`/UBX. Same file, same class name, same `IGps`
interface; the transport and parser are both new. See the driver's
header comment for the full rationale.

**Two things still need a real bench check, not a guess**:
- **Baud rate**: driver defaults to 9600 (NEO-M9N's common factory
  default). If `neo_m9n_bench.cpp` shows `sentences_seen` climbing but
  `checksum_failures` climbing right along with it, the module is very
  likely actually at a different rate — 38400 is the other common
  u-blox default — try passing that to the constructor.
- **TX/RX orientation**: confirm the crossover (module TX → Teensy pin
  7, module RX → Teensy pin 8) is actually wired that way on the bench;
  swapped TX/RX is the single most common mistake here and produces the
  same symptom as a dead port (`sentences_seen` stuck at 0).

`neo_m9n_bench.cpp` prints both `sentences_seen` and `checksum_failures`
alongside fix/position specifically so these two failure modes (dead
port vs. wrong baud) don't both just look like "no fix" — see its header
comment for how to read the four counters together.

<details>
<summary>Original (now resolved) entry, kept for context</summary>

`NeoM9nDriver` assumes the NEO-M9N is wired **I2C/DDC at address 0x42**,
matching the rest of this project's sensor bus. Grepped the whole repo
(README, sitl/README, git log, flight.cpp) for any existing wiring note
and found nothing — this really is unconfirmed, not just unwritten.

**Why it matters**: if the module is actually wired UART instead (common
even on otherwise-I2C/Qwiic projects), this driver will silently see
zero bytes forever and report `fix=false` / `num_sats=0` — indistinguishable
from "no sky view." Before trusting this on hardware: run
`i2c_scan.cpp` (or `neo_m9n_bench.cpp`, which logs an explicit init
ACK/NAK) to confirm the module answers on the I2C bus at 0x42. If it
doesn't, it's UART-wired and this driver needs a rewrite around
`HardwareSerial` instead of `Wire`.

</details>

## Task 2 (IMU) — I2C address unverified

`Icm20948Driver` defaults to `0x68` (AD0 tied low) — the more common
default on generic breakouts, but no `i2c_scan.cpp` run in this repo's
history has confirmed which way AD0 is actually wired on your board
(unlike BMP384, confirmed at 0x77). If `icm20948_bench.cpp` reports init
failure, try passing `0x69` to the constructor.

## Task 2 (IMU) — reset timing used a conservative guess

The ICM-20948 datasheet's electrical-characteristics start-up-time
tables didn't extract cleanly via `pdftotext` (numeric columns landed
misaligned against their row labels). `init()` uses a conservative 20 ms
delay after `DEVICE_RESET` — comfortably longer than any commonly
documented reset time, but not read off the actual table. Worth
re-checking the original PDF directly if init timing ever needs to be
tightened (e.g. for a faster boot-to-arm sequence).

## Task 2 (IMU) — magnetometer freshness isn't tracked separately

`hal.h`'s `ImuSample` has one `valid` flag. `Icm20948Driver` gates it on
a fresh accel+gyro read (needed at full 100 Hz rate); `mag_ut` updates
on its own slower ~10+ ms cadence regardless, so `mag_ut` can lag
`accel_mps2`/`gyro_rps` even on a tick where `valid == true`. This is a
documented trade-off, not a bug, but whoever eventually fuses magnetometer
data (a full attitude estimator, if that's ever built) needs to know
`mag_ut` isn't guaranteed synchronous with the rest of the sample.

## Task 4 — no arm-switch HAL interface exists yet

The PAD → ARMED transition needs an external arm signal, but `hal.h` has
no interface for one, and this task was scoped not to add one without
flagging why. `FlightController::step(bool arm_switch_closed)` takes it
as a plain parameter instead — whoever owns the composition root
(`src/main.cpp` on hardware) would read a real GPIO pin directly and
pass the result in, the same way a clock or logger would be passed if
this were a constructor argument.

**Open question for you**: is a plain bool parameter the right long-term
shape, or would you rather have a formal `IArmSwitch` HAL interface
(one `bool armed()` method, basically) even though it's binary GPIO
rather than a sensor with a `valid` flag? Either works; this was a
judgment call to avoid touching `hal.h` unasked.

## Task 4/5 — thresholds are reasonable placeholders, not flight-qualified

Boost/coast accel thresholds (2.5 g / ~0.2 g), sustain durations (100 ms
/ 50 ms / 50 ms / 2 s), and the complementary filter's alpha values were
each chosen for physical plausibility and tested against synthetic
scenarios — none are derived from your actual motor's thrust curve or
airframe. Worth revisiting once real static-fire or flight data exists;
search `lib/flight/flight.cpp`'s anonymous namespace and
`complementary_filter.h`'s `kDefaultAlpha*` comments for where to change
them.

## Task 5 — complementary filter assumes the body Z axis is vertical

`ComplementaryFilter` extracts "true vertical acceleration" as
`accel_mps2[2] - g`, i.e. it assumes the airframe isn't tumbling and the
IMU's Z axis stays aligned with the direction of travel. A full 3D
attitude estimate (quaternion or similar) would remove this assumption
but is out of scope for a complementary filter — flagged in
`complementary_filter.h`'s class comment. Fine for a stable, well-finned
rocket; would need revisiting if the airframe is expected to tumble
significantly during flight.

## Task 6 — CI verified locally, not on GitHub yet

Ran the exact build+test commands (`make -C sitl`, `pytest sitl/tests`)
standalone, and separately confirmed a deliberately-broken test produces
a non-zero exit rather than a false green. No commit was pushed, so the
actual GitHub Actions run (a genuinely different environment — Ubuntu,
fresh toolchain install, real `actions/checkout`) hasn't executed yet.
Push this branch (or open a PR) when you're ready to see the badge go
green for real.

**Optional follow-up, not done**: a compile-only PlatformIO check for
the `teensy41` target (and maybe the bench environments) would catch a
Teensy-side build break that the SITL-only CI can't see, since there's
no hardware to flash in a GitHub Actions runner. Explicitly out of scope
for this task per the brief; noting it here as a "you might want this
eventually" rather than doing it unasked.

## Task 7 — battery monitor needs a real hardware decision

Per the task's explicit scope, no real driver was written. Open
decisions before `BatteryMonitorDriver` (or whatever it ends up called)
can be built: which ADC channel, what voltage-divider ratio (pack
voltage likely exceeds the Teensy's 3.3V ADC reference), and what
reference voltage/calibration approach. `IBatteryMonitor` (hal.h) and
`SimBatteryMonitor` (sitl/sim/) are ready for it whenever that's decided.

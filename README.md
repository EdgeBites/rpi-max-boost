# rpi-max-boost

Want daily maximum single-core performance and a capped multi-core clock for
stability, power usage, and thermals?

All tested Raspberry Pis reach a much higher single-core overclock frequency
than multi-core, and the Pi does not include a power limit or a per-core
frequency-boost governor.

How to tune it:
1. Get a max stable single-core OC frequency and voltage offset.
2. Test stability on a single core.
3. Start the controller software with the default settings.
4. Stress-test multi-core and adjust `--steps` as needed: lower `--steps`
   (default 5) for a more aggressive multi-core boost, higher `--steps` for a
   lower multi-core frequency.

## What is it?

Low-overhead userspace CPU maximum-frequency controller for the Raspberry Pi 5
(Cortex-A76, one shared cpufreq policy for CPUs 0-3).

It samples aggregate CPU utilization from `/proc/stat` every 50 ms and clamps
`scaling_max_freq`. At startup it sets `scaling_min_freq=500000` and selects the
governor chosen with `--governor` (`conservative` by default; `schedutil` and
`performance` are also supported). For `conservative` it sets
`conservative/up_threshold=50` and `conservative/sampling_rate=sample_interval/3`;
for `schedutil` it sets `schedutil/rate_limit_us=sample_interval/3`.

## Behavior

The startup maximum is read from `cpuinfo_max_freq`:

```text
uncapped       = cpuinfo_max_freq              = 3,400,000 kHz
full_load_cap  = uncapped - 500,000 kHz        = 2,900,000 kHz
```

Reduction is parameterized by `--steps N` (CLI default **5**) and
`--freq-step MHZ` (default **100**):

```text
reduction range = steps × 10%              = 50 percentage points
reduction knee  = 100% − range             = 50% aggregate load
max reduction   = steps × freq-step        = 500 MHz
```

Each step represents **10 percentage points** of aggregate load and
**freq-step MHz** of frequency. The startup table contains one entry per step,
and each entry is the exact OPP that will be written:

| Step | Aggregate load | Reduction | OPP |
|---:|---:|---:|---:|
| 0 | ≤50% | 0 MHz | 3400 MHz |
| 1 | >50–60% | 100 MHz | 3300 MHz |
| 2 | >60–70% | 200 MHz | 3200 MHz |
| 3 | >70–80% | 300 MHz | 3100 MHz |
| 4 | >80–90% | 400 MHz | 3000 MHz |
| 5 | >90–100% | 500 MHz | 2900 MHz |

At exactly 50% the reduction is zero; any load above 50% enters the first step.
The table is finalized at startup against `scaling_available_frequencies`, so
the stored entries are the exact OPPs used.

The default launch (`rpi-max-boost -F` from the systemd unit) uses the CLI and
compile-time default of 5 steps: 50% knee and 500 MHz maximum reduction. At the
default 50 ms sample interval, the conservative `sampling_rate` and schedutil
`rate_limit_us` are 16666 us (16.7 ms).

The single-core >95% trigger is currently disabled.

## Conservative governor settings

At startup (non-dry-run):

| Setting | Value |
|---|---|
| `scaling_min_freq` | `500000` |
| `scaling_governor` | `conservative` |
| `conservative/up_threshold` | `50` |
| `conservative/sampling_rate` | `sample_interval / 3`, minimum `8000 us` |
| `freq_step` | left unchanged (default 5%) |
| `down_threshold` | left unchanged (default 20%) |
| `sampling_down_factor` | left unchanged (default 1) |

The kernel requires at least two scheduler ticks of sampling interval. On the
Pi 5 kernel this is **8000 us (8 ms)**, so:

```text
effective_sampling_ms = max(sample_ms / 3, 8)
```

The daemon does not restore the governor, the conservative tunables, or
`scaling_max_freq` on exit.

## Power estimation and limit

The daemon builds a CPU-only power lookup table at startup:

```text
rows:    500..3500 MHz, 100 MHz steps = 31
columns: 101 usage buckets
type:    uint16_t mW
size:    6,262 bytes
```

Measured CPU-only VDD_CORE calibration (median, mW, fan at PWM 255):

| MHz | 0% | 25% | 50% | 75% | 100% |
|---:|---:|---:|---:|---:|---:|
| 500 | 548 | 804 | 889 | 973 | 1062 |
| 1000 | 663 | 917 | 1180 | 1419 | 1613 |
| 1500 | 802 | 1139 | 1508 | 1933 | 2307 |
| 2000 | 922 | 1511 | 2097 | 2660 | 3313 |
| 2500 | 1152 | 2018 | 2971 | 3881 | 4647 |
| 3000 | 1459 | 2802 | 3985 | 5265 | 6810 |
| 3100 | 1540 | 2978 | 4415 | 5879 | 7372 |
| 3200 | 1612 | 3220 | 4694 | 6294 | 7898 |
| 3300 | 1718 | 3439 | 5060 | 6833 | 8357 |
| 3400 | 1711 | 3442 | 5243 | 6902 | 8679 |

The 31 x 101 table is built from 31 frequency rows x 5 usage points (155
points) compiled into the binary. At startup `/etc/rpi-max-boost-power.csv`
overrides the built-in table if present. Accepted columns:

```text
freq_mhz,usage_pct,power_mw
freq_mhz,workers,usage_pct,power_mw
```

The 100 MHz rows between measured frequencies are interpolated; the 3500 MHz
row holds 3400 MHz (no OPP).

`--power-limit MW` enables a CPU power limit (default 0, disabled). By default
the daemon reads `scaling_cur_freq` and looks up the estimated CPU power in
the table. The cap is reduced by one `--freq-step` when the estimate exceeds
the limit plus 5% hysteresis, and raised after three consecutive low samples.

`--power-sample-hz HZ` (default 0, disabled) switches the limit to real PMIC
measurements instead of the lookup table: one
`vcgencmd pmic_read_adc VDD_CORE_V VDD_CORE_A` call (~3 ms) every 1/HZ
seconds, with P = V x A. Sampling only runs when a power limit is enabled.
If a sample fails, that cycle falls back to the lookup table.

The 3500 MHz row is reserved for a future/overclocked policy; the current OPP
table tops out at 3400 MHz.

### Power sampling overhead

Measured on a Pi 5 (5 s dry-run, CPU time for the daemon plus children):

| Mode | CPU / 5 s | % of one core | % of 4 cores |
|---|---:|---:|---:|
| lookup table (no `-p`) | 0.011 s | 0.22% | 0.05% |
| `-p 1` | 0.024 s | 0.48% | 0.12% |
| `-p 2` | 0.044 s | 0.88% | 0.22% |
| `-p 10` | 0.075 s | 1.50% | 0.37% |

Each PMIC sample costs ~3 ms wall (~1.3 ms CPU); the remainder is firmware
mailbox wait. 1–2 Hz is the recommended range. The lookup table refreshes
every sample interval (50 ms), while PMIC measurements are up to `1/HZ`
seconds stale.

## 500 MHz -> max ramp estimate

With `freq_step=5%` (the conservative default) and the 3.4 GHz policy max:

```text
500 -> 3400: 18 samples
500 -> 2800: 17 samples
```

Time = samples x effective_sampling_ms.

| sample_ms | requested rate | effective rate | 500->3400 | 500->2800 |
|---:|---:|---:|---:|---:|
| 1-23 | sample/3 ms | 8 ms (floor) | 144 ms | 136 ms |
| 24 | 8 ms | 8 ms | 144 ms | 136 ms |
| 25 | 8.3 ms | 8.3 ms | 150 ms | 142 ms |
| 30 | 10 ms | 10 ms | 180 ms | 170 ms |
| 36 | 12 ms | 12 ms | 216 ms | 204 ms |
| 42 | 14 ms | 14 ms | 252 ms | 238 ms |
| 48 | 16 ms | 16 ms | 288 ms | 272 ms |
| 54 | 18 ms | 18 ms | 324 ms | 306 ms |
| 60 | 20 ms | 20 ms | 360 ms | 340 ms |
| 66 | 22 ms | 22 ms | 396 ms | 374 ms |
| 72 | 24 ms | 24 ms | 432 ms | 408 ms |
| 78 | 26 ms | 26 ms | 468 ms | 442 ms |
| 84 | 28 ms | 28 ms | 504 ms | 476 ms |
| 90 | 30 ms | 30 ms | 540 ms | 510 ms |
| 96 | 32 ms | 32 ms | 576 ms | 544 ms |
| 100 | 33.3 ms | 33.3 ms | 600 ms | 567 ms |

`up_threshold=50` starts the ramp at 50% load; it does not change the
per-sample time.

The full ramp is longer than the `rpi-max-boost` clamp latency
(~3 x sample_ms) for every row. The near-max edge case (one final step
reaching max before the clamp) is only closed when the effective sampling
interval exceeds 3 x sample_ms, which holds only for sample_ms 1-2 with the
8 ms floor.

## Write dwell and ramp-up

The daemon samples at the configured interval and defines the write dwell as
**`--dwell-mult` x the sample interval** (default 1). At the default 50 ms
sampling, the dwell is **50 ms**; writes can occur at most every **50 ms**,
or **20 writes/sec**.

Downward changes are applied directly to the desired OPP after the dwell.
Upward changes are asymmetric: the governor raises the cap by only **one OPP
step per dwell**.

For example, recovering from the default full-load floor of 2900 MHz to
3400 MHz takes five steps:

```text
2900 -> 3000 -> 3100 -> 3200 -> 3300 -> 3400
```

That is approximately 250 ms at the default 50 ms dwell. If the
desired target falls during the ramp, the governor immediately jumps down to
the lower target after the dwell.

Separately, the conservative governor ramps the actual frequency at its own
`sampling_rate`; the dwell above controls only the `scaling_max_freq` clamp.

## Overhead

Normal steady-state operation uses:

- 2 persistent file descriptors: `/proc/stat` and `scaling_max_freq`
- one 128-byte `pread()` from `/proc/stat` per sample interval
- one `pwrite()` only when the effective OPP changes and dwell permits
- fallback to `lseek()` + `write()` if sysfs rejects `pwrite()`
- no allocation, threads, per-core parsing, or per-tick logging
- integer-only mapping in the loop
- the selected governor adds its own wakeups (`sampling_rate` / `rate_limit_us`, 16.7 ms at the default)

The default sample interval is 50 ms and the default dwell multiplier is 1,
so the write dwell is 50 ms.
The wakeup interval is the dominant power cost.

## Command-line options

Reduction steps, frequency step, and sample interval are runtime parameters:

```bash
# Defaults: 5 steps, 100 MHz per step, 50 ms sampling
sudo ./rpi-max-boost

# Explicit defaults
sudo ./rpi-max-boost --steps 5 --freq-step 100 --sample-ms 50

# Three 50 MHz steps, 50 ms sampling; dwell stays 50 ms (dwell-mult 1)
sudo ./rpi-max-boost --steps 3 --freq-step 50 --sample-ms 50

# CPU power limit of 5 W (lookup table)
sudo ./rpi-max-boost --power-limit 5000

# CPU power limit using real PMIC measurements at 2 Hz
sudo ./rpi-max-boost --power-limit 5000 -p 2

# Use schedutil instead of conservative
sudo ./rpi-max-boost -g schedutil

# Performance governor (pinned to the cap, no tunables)
sudo ./rpi-max-boost -g performance

# Back off on rpi_volt under-voltage: 3 steps/s (default 1)
sudo ./rpi-max-boost -u 3 --power-limit 2000

# Write dwell = 2 x sample interval (100 ms at the default)
sudo ./rpi-max-boost -d 2

# Sample every second; write dwell becomes 1 second (use -d 2 for 2 s)
sudo ./rpi-max-boost --sample-ms 1000
```

`--steps` accepts 0–10; 0 disables load-based reduction. `--freq-step` accepts 1–1000 MHz.
`--sample-ms` accepts 1–3,600,000. `--power-limit` accepts 0–100000 mW;
0 disables the limit. `--power-sample-hz` accepts 0–1000; 0 uses the lookup
table. The write dwell is `--dwell-mult` x the sample interval (default 1).

`--uv-backoff[=N]` (default off) enables under-voltage backoff: while the
`rpi_volt` alarm is active it drops N `--freq-step`s per second (N 0..20,
default 1); the cap is released 1 s after UV clears.

By default the daemon forks into the background, writes its PID to
`/run/rpi-max-boost.pid`, appends to `/var/log/rpi-max-boost.log`, and kills
any existing `rpi_max_boost` or `rpi-max-boost` instance at startup. Use
`-F` / `--foreground` to keep it attached (systemd, debugging).

## Repository layout

| Path | Purpose |
|---|---|
| `rpi-max-boost.c` | Daemon source |
| `Makefile` | Build and install rules |
| `rpi-max-boost.service` | Hardened systemd unit |
| `power_cal.py` | Measure VDD_CORE power across frequency and load |
| `uv_test.py` | Characterise under-voltage events under load |
| `build_power_table.py` | Build a power calibration CSV from raw measurements |
| `update_builtin_table.py` | Update `builtin_power_points[]` in the C source |

## Build

On the Pi:

```bash
make
```

The compile-time default is `REDUCTION_STEPS=5`. Override the default at build
time if needed:

```bash
make REDUCTION_STEPS=3
```

The Makefile selects:

```text
-O3 -flto -mcpu=cortex-a76 -mtune=cortex-a76
```

Additional flags include function/data sections, PLT avoidance,
link-time garbage collection, RELRO, and immediate binding.

The default build is **static musl**:

```bash
sudo apt-get install musl-tools   # build host only
make                              # static musl
make glibc                        # static glibc alternative
make STATIC=0 LIBC=glibc          # dynamic glibc alternative
```

Static musl measured **112 KiB RSS / 96 KiB PSS** live, with a 67 KiB binary.
Static glibc measured 608 KiB RSS / 592 KiB PSS, with a 520 KiB text section.

On non-AArch64 hosts the A76 flags are omitted automatically. Override
explicitly if needed:

```bash
make NATIVE_FLAGS='-mcpu=cortex-a76 -mtune=cortex-a76'
```

## Test without writing sysfs

```bash
./rpi-max-boost --dry-run --verbose
```

`--dry-run` does not require root. It prints the startup table and any target
changes.

To test against a fake policy directory:

```bash
mkdir -p /tmp/rpi-max-boost/policy0
printf '500000\n'  > /tmp/rpi-max-boost/policy0/cpuinfo_min_freq
printf '3400000\n' > /tmp/rpi-max-boost/policy0/cpuinfo_max_freq
printf '500000\n'  > /tmp/rpi-max-boost/policy0/scaling_min_freq
printf '2500000\n' > /tmp/rpi-max-boost/policy0/scaling_max_freq
printf '500000 600000 700000 800000 900000 1000000 1100000 1200000 1300000 1400000 1500000 1600000 1700000 1800000 1900000 2000000 2100000 2200000 2300000 2400000 2500000 2600000 2700000 2800000 2900000 3000000 3100000 3200000 3300000 3400000\n' \
  > /tmp/rpi-max-boost/policy0/scaling_available_frequencies

timeout -s TERM 0.55 ./rpi-max-boost \
  --dry-run --verbose \
  --policy-dir /tmp/rpi-max-boost/policy0
```

## Install

```bash
sudo make install
sudo systemctl daemon-reload
sudo systemctl enable --now rpi-max-boost
```

### Service hardening

The unit runs with `ProtectHome=yes`, `ProtectSystem=strict`, `PrivateTmp=yes`,
`NoNewPrivileges=yes`, `MemoryMax=32M`, `TasksMax=8`.

`ProtectHome=yes` makes `/home`, `/root` and `/run/user` inaccessible to the
service, so the binary and any files it needs must live outside those paths
(`/usr/local/sbin/rpi-max-boost` is fine). `TasksMax=8` and `MemoryMax=32M`
leave room for the short-lived `/bin/sh` + `vcgencmd` child used by
`--power-sample-hz`; with `TasksMax=1` the sample fork would fail.

Check status:

```bash
systemctl status rpi-max-boost
journalctl -u rpi-max-boost -f
```

Inspect the active limit:

```bash
cat /sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq
cat /sys/devices/system/cpu/cpufreq/policy0/scaling_cur_freq
cat /sys/devices/system/cpu/cpufreq/policy0/scaling_governor
```

## Uninstall

```bash
sudo systemctl disable --now rpi-max-boost
sudo make uninstall
sudo systemctl daemon-reload
```

## Recovery

The daemon never restores `scaling_max_freq` or the governor on exit. If it is
stopped, the last written cap and the conservative governor remain. To uncap
and restore a governor manually:

```bash
echo 3400000 | sudo tee /sys/devices/system/cpu/cpufreq/policy0/scaling_max_freq
echo schedutil | sudo tee /sys/devices/system/cpu/cpufreq/policy0/scaling_governor
```

## Notes

- Must run as root unless `--dry-run` is used.
- Sets `scaling_governor=conservative` at startup and does not restore it.
- Enforces `scaling_min_freq=500000` at startup.
- Aggregate utilization across all four cores is used because there is one
  policy for CPUs 0-3.
- `idle + iowait` is treated as idle.
- The daemon does not restore `scaling_max_freq` or the governor on exit.
- The mapping is intentionally inverse: higher load lowers the cap by up to
  500 MHz with the default 5 steps.

## Disclaimer

This software changes CPU frequency and governor settings and is intended to be
used together with overclocking or under-voltage configurations. Incorrect
settings can cause instability, crashes, data corruption, or hardware damage.
Use at your own risk; the authors provide no warranty of any kind.

## License

MIT — see [LICENSE](LICENSE). Copyright (c) 2026 EdgeBites.com.

#!/usr/bin/env python3
"""Measure CPU-only VDD_CORE power across frequency and load.

Full 10 s dwell per point. Points that throttle (active throttle bits or a new
under-voltage/throttle "occurred" bit) are recorded and marked invalid, then
the run continues. Results append to raw.csv/summary.csv, so an interrupted
run can be restarted and will skip completed points.
"""
import argparse
import datetime
import os
import subprocess
import time

POLICY = "/sys/devices/system/cpu/cpufreq/policy0"

DEFAULT_FREQS = [3100000, 3200000, 3300000]
DEFAULT_WORKERS = [0, 1, 2, 3, 4]

WARMUP = 3.0
MEASURE = 10
INTERVAL = 1.0
COOLDOWN_C = 40.0
COOLDOWN_TIMEOUT = 180.0
TEMP_ABORT_C = 85.0

OCCURRED_MASK = 0xF0000
ACTIVE_MASK = 0xF


def log(msg):
    print(msg, file=LOG)
    LOG.flush()


def rd(path):
    with open(path) as f:
        return f.read().strip()


def wr(path, value):
    with open(path, "w") as f:
        f.write(str(value))


def cpu_stat():
    with open("/proc/stat") as f:
        parts = f.readline().split()
    values = [int(x) for x in parts[1:]]
    idle = values[3] + values[4]
    return idle, sum(values)


def pmic():
    out = subprocess.check_output(["vcgencmd", "pmic_read_adc"], text=True)
    voltage = None
    current = None
    for line in out.splitlines():
        if "VDD_CORE_V" in line:
            voltage = float(line.split("=")[1].rstrip("V"))
        elif "VDD_CORE_A" in line:
            current = float(line.split("=")[1].rstrip("A"))
    return voltage, current


def temperature():
    out = subprocess.check_output(["vcgencmd", "measure_temp"], text=True)
    return float(out.split("=")[1].split("'")[0])


def throttled_bits():
    out = subprocess.check_output(["vcgencmd", "get_throttled"], text=True)
    return int(out.split("=")[1].strip(), 16)


def set_governor(name):
    wr(POLICY + "/scaling_governor", name)


def set_frequency(freq):
    wr(POLICY + "/scaling_setspeed", freq)
    time.sleep(0.3)
    return int(rd(POLICY + "/scaling_cur_freq"))


def stop_daemon():
    subprocess.run(["pkill", "-TERM", "-x", "rpi-max-boost"], check=False)
    for _ in range(50):
        if subprocess.run(["pgrep", "-x", "rpi-max-boost"],
                          stdout=subprocess.DEVNULL).returncode != 0:
            return
        time.sleep(0.1)


def start_daemon():
    logf = open("/var/log/rpi-max-boost.log", "a")
    subprocess.Popen(
        ["setsid", "nice", "-n", "10", "/usr/local/sbin/rpi-max-boost",
         "--steps", "5", "--sample-ms", "25"],
        stdout=logf, stderr=logf, start_new_session=True)
    logf.close()


def fan_full():
    for h in os.listdir("/sys/class/hwmon"):
        base = "/sys/class/hwmon/" + h
        try:
            if rd(base + "/name") != "pwmfan":
                continue
            wr(base + "/pwm1_enable", 1)
            wr(base + "/pwm1", 255)
        except OSError:
            pass


def cooldown():
    deadline = time.time() + COOLDOWN_TIMEOUT
    while time.time() < deadline:
        if temperature() <= COOLDOWN_C:
            return
        time.sleep(1)
    log("  cooldown timed out at %.1f C" % temperature())


def measure_point(cf, freq, workers, stop_flag):
    proc = None
    if workers > 0:
        proc = subprocess.Popen(
            ["stress-ng", "--cpu", str(workers), "--timeout",
             str(int(WARMUP + MEASURE * INTERVAL) + 5) + "s"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(WARMUP)
        samples = []
        dirty = False
        thr_before = throttled_bits()
        prev_idle, prev_total = cpu_stat()
        for _ in range(MEASURE):
            time.sleep(INTERVAL)
            idle, total = cpu_stat()
            if total > prev_total:
                busy = (total - prev_total) - max(0, idle - prev_idle)
                usage_bp = int(busy * 10000 / (total - prev_total))
            else:
                usage_bp = 0
            prev_idle, prev_total = idle, total
            voltage, current = pmic()
            temp = temperature()
            thr = throttled_bits()
            actual = int(rd(POLICY + "/scaling_cur_freq"))
            power = voltage * current * 1000.0
            active = thr & ACTIVE_MASK
            new_occ = (thr & ~thr_before) & OCCURRED_MASK
            freq_ok = actual == freq
            if active or new_occ or not freq_ok:
                dirty = True
            cf.write("%d,%d,%d,%d,%.6f,%.6f,%.1f,%.1f,0x%x,%d\n" % (
                freq, actual, workers, usage_bp, voltage, current,
                power, temp, thr, 0 if dirty else 1))
            cf.flush()
            samples.append((usage_bp, power, temp, freq_ok, dirty))
            if active or new_occ:
                break
            if temp >= TEMP_ABORT_C:
                log("  TEMP %.1f C, aborting run" % temp)
                stop_flag[0] = True
                break
        return samples, dirty
    finally:
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except Exception:
                proc.kill()


def load_done(summary):
    done = set()
    if not os.path.exists(summary):
        return done
    with open(summary) as f:
        next(f, None)
        for line in f:
            parts = line.strip().split(",")
            if len(parts) >= 2:
                try:
                    done.add((int(parts[0]), int(parts[1])))
                except ValueError:
                    pass
    return done


def main():
    global LOG, WARMUP, MEASURE, COOLDOWN_C
    ap = argparse.ArgumentParser()
    ap.add_argument("--freqs", default=",".join(str(f) for f in DEFAULT_FREQS))
    ap.add_argument("--workers", default=",".join(str(w) for w in DEFAULT_WORKERS))
    ap.add_argument("--out", default=None)
    ap.add_argument("--warmup", type=float, default=WARMUP)
    ap.add_argument("--measure", type=int, default=MEASURE)
    ap.add_argument("--cooldown-c", type=float, default=COOLDOWN_C)
    args = ap.parse_args()

    WARMUP = args.warmup
    MEASURE = args.measure
    COOLDOWN_C = args.cooldown_c

    freqs = [int(x) for x in args.freqs.split(",") if x.strip()]
    workers_list = [int(x) for x in args.workers.split(",") if x.strip()]

    out = args.out or ("/var/tmp/rpi-max-boost-power-cal-" +
                       datetime.datetime.now().strftime("%Y%m%d-%H%M%S"))
    os.makedirs(out, exist_ok=True)
    try:
        os.unlink("/var/tmp/rpi-max-boost-power-cal-latest")
    except FileNotFoundError:
        pass
    os.symlink(out, "/var/tmp/rpi-max-boost-power-cal-latest")

    raw = os.path.join(out, "raw.csv")
    summary = os.path.join(out, "summary.csv")
    LOG = open(os.path.join(out, "run.log"), "a", buffering=1)

    done = load_done(summary)
    fresh = not os.path.exists(raw)
    stop_flag = [False]

    fan_full()
    stop_daemon()
    set_governor("userspace")
    try:
        with open(raw, "a") as cf, open(summary, "a") as sf:
            if fresh:
                cf.write("freq_target_khz,freq_actual_khz,workers,usage_bp,"
                         "vdd_core_v,vdd_core_a,power_mw,temp_c,throttled,valid\n")
                sf.write("freq_mhz,workers,usage_pct,power_mw,samples,valid,"
                         "throttle,temp_max\n")
                cf.flush()
                sf.flush()
            for freq in freqs:
                if stop_flag[0]:
                    break
                for workers in workers_list:
                    if stop_flag[0]:
                        break
                    if (freq // 1000, workers) in done:
                        log("skip %d MHz / %d workers (done)" % (freq // 1000, workers))
                        continue
                    cooldown()
                    actual = set_frequency(freq)
                    log("freq target %d actual %d workers %d" % (freq, actual, workers))
                    samples, dirty = measure_point(cf, freq, workers, stop_flag)
                    if not samples:
                        log("  no samples")
                        continue
                    usage_avg = sum(s[0] for s in samples) / len(samples)
                    power_avg = sum(s[1] for s in samples) / len(samples)
                    temp_max = max(s[2] for s in samples)
                    valid = 0 if dirty or actual != freq else 1
                    sf.write("%d,%d,%.2f,%.1f,%d,%d,0x%x,%.1f\n" % (
                        freq // 1000, workers, usage_avg / 100.0,
                        power_avg, len(samples), valid,
                        throttled_bits(), temp_max))
                    sf.flush()
                    log("  usage %.2f%% power %.1f mW samples %d valid %d temp %.1f" % (
                        usage_avg / 100.0, power_avg, len(samples), valid, temp_max))
    finally:
        subprocess.run(["pkill", "-TERM", "-x", "stress-ng"], check=False)
        set_governor("conservative")
        start_daemon()
        log("DONE%s" % (" (aborted)" if stop_flag[0] else ""))
        with open(os.path.join(out, "done"), "w") as f:
            f.write("done\n")


if __name__ == "__main__":
    main()

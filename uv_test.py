#!/usr/bin/env python3
"""Characterise the under-voltage condition under load.

Pins a frequency, runs N stress-ng workers, and polls the rpi_volt
in0_lcrit_alarm at ~10 ms while sampling VDD_CORE V/A, frequency and die
temperature at ~100 ms. Writes every transition and a full sample log.

The kernel also logs "Undervoltage detected!" / "Voltage normalised" to dmesg;
run.log captures the tail after the run.
"""
import argparse
import os
import subprocess
import time

POLICY = "/sys/devices/system/cpu/cpufreq/policy0"
ALARM = "/sys/class/hwmon/hwmon3/in0_lcrit_alarm"
TEMP = "/sys/class/thermal/thermal_zone0/temp"
DAEMON = "/usr/local/sbin/rpi-max-boost"


def rd(path):
    with open(path) as f:
        return f.read().strip()


def wr(path, value):
    with open(path, "w") as f:
        f.write(str(value))


def pmic():
    out = subprocess.check_output(["vcgencmd", "pmic_read_adc"], text=True)
    v = None
    a = None
    ext5 = None
    for line in out.splitlines():
        if "VDD_CORE_V" in line:
            v = float(line.split("=")[1].rstrip("V"))
        elif "VDD_CORE_A" in line:
            a = float(line.split("=")[1].rstrip("A"))
        elif "EXT5V_V" in line:
            ext5 = float(line.split("=")[1].rstrip("V"))
    return v, a, ext5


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
        ["setsid", "nice", "-n", "10", DAEMON,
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--freq", type=int, default=3400000)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    out = args.out or ("/var/tmp/rpi-max-boost-uv-test-%d-%dw" % (args.freq // 1000, args.workers))
    os.makedirs(out, exist_ok=True)
    samples = open(os.path.join(out, "samples.csv"), "w")
    events = open(os.path.join(out, "events.csv"), "w")
    log = open(os.path.join(out, "run.log"), "w", buffering=1)

    def say(msg):
        print(msg, file=log)

    samples.write("t,elapsed_s,uv,vdd_v,vdd_a,power_mw,ext5_v,freq_khz,temp_c\n")
    events.write("event,elapsed_s,vdd_v,vdd_a,power_mw,ext5_v,freq_khz,temp_c\n")

    fan_full()
    stop_daemon()
    wr(POLICY + "/scaling_governor", "userspace")
    wr(POLICY + "/scaling_setspeed", args.freq)
    time.sleep(0.3)
    actual = rd(POLICY + "/scaling_cur_freq")
    say("freq target %d actual %s workers %d duration %.1f" % (
        args.freq, actual, args.workers, args.duration))

    proc = None
    if args.workers > 0:
        proc = subprocess.Popen(
            ["stress-ng", "--cpu", str(args.workers), "--timeout",
             str(int(args.duration) + 5) + "s"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    start = time.time()
    last_sample = 0.0
    v = a = ext5 = None
    uv_prev = 0
    uv_events = 0
    uv_time = 0.0
    uv_since = None
    try:
        while time.time() - start < args.duration:
            now = time.time()
            elapsed = now - start
            try:
                uv = int(rd(ALARM))
            except OSError:
                uv = 0
            if now - last_sample >= 0.1:
                v, a, ext5 = pmic()
                freq = rd(POLICY + "/scaling_cur_freq")
                temp = int(rd(TEMP)) / 1000.0
                power = (v * a * 1000.0) if (v is not None and a is not None) else 0.0
                samples.write("%.3f,%.3f,%d,%s,%s,%.1f,%s,%s,%.1f\n" % (
                    now, elapsed, uv, v, a, power, ext5, freq, temp))
                samples.flush()
                last_sample = now
            if uv != uv_prev:
                power = (v * a * 1000.0) if (v is not None and a is not None) else 0.0
                events.write("%s,%.3f,%s,%s,%.1f,%s,%s,%.1f\n" % (
                    "start" if uv else "end", elapsed, v, a, power, ext5,
                    rd(POLICY + "/scaling_cur_freq"),
                    int(rd(TEMP)) / 1000.0))
                events.flush()
                if uv:
                    uv_events += 1
                    uv_since = now
                elif uv_since is not None:
                    uv_time += now - uv_since
                    uv_since = None
                uv_prev = uv
            time.sleep(0.01)
    finally:
        if uv_since is not None:
            uv_time += time.time() - uv_since
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except Exception:
                proc.kill()
        wr(POLICY + "/scaling_governor", "conservative")
        start_daemon()
        say("uv_events %d uv_time %.2fs" % (uv_events, uv_time))
        try:
            dmesg = subprocess.check_output(
                ["dmesg"], text=True, stderr=subprocess.DEVNULL)
            tail = [l for l in dmesg.splitlines()
                    if "ndervoltage" in l or "ormalised" in l]
            say("--- dmesg uv tail ---")
            for line in tail[-20:]:
                say(line)
        except Exception:
            pass
        samples.close()
        events.close()
        log.close()


if __name__ == "__main__":
    main()

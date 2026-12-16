#!/usr/bin/env python3
"""Replace builtin_power_points[] in rpi-max-boost.c from the calibration CSV."""
import re
import sys

if len(sys.argv) < 2:
    raise SystemExit("usage: %s POWER_CSV [SOURCE_C]" % sys.argv[0])
csv_path = sys.argv[1]
src_path = sys.argv[2] if len(sys.argv) > 2 else "rpi-max-boost.c"

rows = []
with open(csv_path) as f:
    for line in f:
        line = line.strip()
        if not line or line.startswith("#") or line.startswith("freq_mhz"):
            continue
        freq, usage, power = line.split(",")
        rows.append((int(freq), int(usage), int(power)))

if not rows:
    raise SystemExit("no rows in " + csv_path)

arr = ["static const struct power_cal_point builtin_power_points[] = {"]
for freq, usage, power in rows:
    arr.append("    { %7du, %5du, %5du }," % (freq * 1000, usage * 100, power))
arr.append("};")
arr_text = "\n".join(arr)

s = open(src_path).read()
pat = re.compile(
    r"static const struct power_cal_point builtin_power_points\[\] = \{.*?\n\};",
    re.S)
if not pat.search(s):
    raise SystemExit("builtin_power_points block not found")

s = pat.sub(arr_text, s, count=1)
open(src_path, "w").write(s)
print("replaced builtin_power_points with %d points" % len(rows))

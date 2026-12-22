"""Prints the diagnostic events of a replay log (the V lines): python tools/events.py rec_123.csv
grab   ok(1/0)  peak mA  ms          did the claw close on something, how hard, how long it waited
open   height   was closed(1/0)      where the claw opened, and whether it was holding something
liftto wanted   got      ms          the lift's height against what was asked
fix    dx dy (field in)   gain       what the wall sensors said the odom was off by (0 0 0 = no usable reading)
fixrej dx dy                         the sensors disagreed by too much: ignored
lane   left sensor mm (3.75 in = 95) odom x*10   heading     at the loader lane, after the fix"""
import sys
for line in open(sys.argv[1], encoding="utf-8", errors="replace"):
    line = line.strip()
    if not line.startswith("V,"):
        continue
    f = line.split("*")[0].split(",")
    t, tag, a, b, c = int(f[2]) / 1000, f[3], *(int(v) / 100 for v in f[4:7])
    note = {"grab": f"{'GRIPPED' if a else 'MISSED '} peak {b:.0f} mA, waited {c:.0f} ms", "open": f"at {a:.1f} in, {'holding' if b else 'EMPTY'}",
            "liftto": f"wanted {a:.1f}, got {b:.1f}, {c:.0f} ms", "fix": f"dx {a:+.2f} dy {b:+.2f} gain {c:.2f}", "fixrej": f"dx {a:+.2f} dy {b:+.2f}",
            "tilt": f"pitch {a:+.1f} deg (nose up), roll {b:+.1f} deg (right side down)", "build": f"compiled on day {a:.0f} at {int(b/100):04d} (hhmm)", "toggle": f"back sensor {a:.0f} mm, odom x {b/10:.1f}, heading {c:.0f}", "lane": f"gap after correction {a / 25.4:.2f} in (want 3.75); second reading {b / 25.4:.2f} in (negative = no correction needed); heading {c:.0f}", "slope": f"model has taken out {a:.2f} in of downhill slide so far (K {b:.4f} in/in)", "togcol": f"hue left {a:.0f} right {b:.0f}, prox {c:.0f} (left*1000+right); red = hue <20 or >345"}.get(tag, f"{a} {b} {c}")
    print(f"{t:6.2f} s  {tag:7} {note}")

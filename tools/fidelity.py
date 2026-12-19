#!/usr/bin/env python3
"""How much does the CODE lose of what you pushed? Converts a recording, then runs the generated pid_odom_set / pid_turn_set lines on a perfect
robot (it goes exactly where it is told, heading = the way it drives, or the heading given), and compares that with the recording:

  python fidelity.py rec.csv [more.csv] [--start X Y DIR] [--all]

per key point: how far the code's stop is from where you stopped (in) and how far its heading is from yours (deg); and how far the code's path is from
the path you pushed (worst / mean). A real robot adds its own error on top, so this is the floor: anything here is the converter's fault, not the robot's.
"""
import math
import re
import sys

import path_to_auton as P

EZ = False   # --ez: run the drives through EZ-Template's own path code (smoothing + look-ahead) instead of straight lines
NUM = r"(-?\d+(?:\.\d+)?)"


def run_code(code, start_pose=(0.0, 0.0, 0.0)):
    """Executes the generated lines. Returns (trace, stops): trace = [(x, y, heading)], stops = the pose after each motion command."""
    x, y, h = start_pose
    trace, stops = [(x, y, h)], []
    run_code.starts = []   # [(heading error in deg at the start of each drive, the command)]
    body = code[code.index("{", code.index("void ")):]
    for cmd in re.split(r";\s*\n", body.replace("//", "\n//")):   # one statement at a time (comments are dropped below)
        cmd = " ".join(l.split("//")[0] for l in cmd.splitlines()).strip()
        m = re.match(r"chassis\.pid_odom_set\((.*)\s*,\s*true\)", cmd, re.S)
        if m:
            wps = re.findall(r"\{\{" + NUM + r"_in,\s*" + NUM + r"_in(?:,\s*" + NUM + r"_deg)?\},\s*ez::(fwd|rev),\s*(\d+)\}", cmd)
            if not wps:   # a single waypoint without the outer braces: {{x_in, y_in[, h_deg]}, dir, speed}
                wps = re.findall(r"\{" + r"\{" + NUM + r"_in,\s*" + NUM + r"_in(?:,\s*" + NUM + r"_deg)?\},\s*ez::(fwd|rev),\s*(\d+)\}", cmd)
            if wps:
                a0 = P.bearing((x, y), (float(wps[0][0]), float(wps[0][1]))) + (180 if wps[0][3] == "rev" else 0)
                run_code.starts.append((P.wrap(a0 - h), cmd[:36]))
            if EZ and wps:   # the robot's real path: injected, smoothed and chased with the look-ahead
                lst = [(float(a), float(b), float(c) if c != "" else None, d) for a, b, c, d, _ in wps]
                tr = P.follow(P.ez_path((x, y), lst))
                for q in tr[1:]:
                    trace.append((q[0], q[1], h))
                x, y = tr[-1]
                last = lst[-1]
                a2 = P.bearing(tr[-2], tr[-1]) + (180 if last[3] == "rev" else 0) if len(tr) > 1 else h
                h = last[2] if last[2] is not None else a2
                stops.append((x, y, h, cmd[:40]))
                continue
            for i, (wx, wy, wh, d, _sp) in enumerate(wps):
                wx, wy = float(wx), float(wy)
                if math.hypot(wx - x, wy - y) < 1e-6:
                    continue
                a = P.bearing((x, y), (wx, wy)) + (180 if d == "rev" else 0)
                last = i == len(wps) - 1
                nh = float(wh) if wh != "" else a
                # the robot is turning toward the way it drives while it goes: sample the segment
                n = max(2, int(math.hypot(wx - x, wy - y) / 0.5))
                for k in range(1, n + 1):
                    f = k / n
                    trace.append((x + f * (wx - x), y + f * (wy - y), a if not (last and wh != "") else a + f * P.wrap(nh - a)))
                x, y, h = wx, wy, nh if last else a
            stops.append((x, y, h, cmd[:40]))
            continue
        m = re.match(r"chassis\.pid_turn_set\(" + NUM + r"_deg,", cmd)
        if m:
            h = float(m.group(1))
            trace.append((x, y, h))
            stops.append((x, y, h, cmd[:40]))
            continue
        m = re.match(r"chassis\.pid_turn_set\(\{" + NUM + r"_in,\s*" + NUM + r"_in\},\s*ez::(fwd|rev)", cmd)
        if m:
            h = P.bearing((x, y), (float(m.group(1)), float(m.group(2)))) + (180 if m.group(3) == "rev" else 0)
            trace.append((x, y, h))
            stops.append((x, y, h, cmd[:40]))
    return trace, stops


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0 if L2 == 0 else max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def path_dev(R, trace, i0=0, i1=None):
    pts = [(t[0], t[1]) for t in trace]
    out = []
    for i in range(i0, (i1 if i1 is not None else R.n)):
        out.append(min(seg_dist((R.x[i], R.y[i]), pts[j], pts[j + 1]) for j in range(len(pts) - 1)))
    return out


def check(R, name="t", start=None, quiet=False):
    T = {}
    code = P.convert(R, name, start=start, targets=T)
    st0 = (0.0, 0.0, 0.0)
    trace, stops = run_code(code, st0)
    rows = []
    kps = P.keypoints(R)
    at = 0   # stops are in order: a key point is the LAST stop of the cluster of stops (turns in place) at its place, after the previous key point
    for k, K in enumerate(kps):
        tp = T["pts"][k]["pose"]
        rp = P.kp_pose(R, K)
        if not stops:
            break
        near = [j for j in range(at, len(stops)) if math.hypot(stops[j][0] - tp[0], stops[j][1] - tp[1]) < 2.5]
        if near:   # the stop there whose heading is closest to yours (turns in place make several stops at one place)
            j = min(near[:4], key=lambda j: abs(P.wrap(stops[j][2] - rp[2])))
            at = j + 1
        else:
            j = min(range(len(stops)), key=lambda j: math.hypot(stops[j][0] - tp[0], stops[j][1] - tp[1]))
        s = stops[j]
        rows.append((k, K["still"], sorted(e[1] for e in K["events"]), math.hypot(s[0] - rp[0], s[1] - rp[1]), P.wrap(s[2] - rp[2])))
    dev = path_dev(R, trace)
    if not quiet:
        print(f"{'kp':>3} {'still':>5} {'events':<14} {'pos err in':>10} {'head err deg':>12}")
        for k, still, ev, pe, he in rows:
            print(f"{k:>3} {str(still):>5} {','.join(ev):<14} {pe:>10.2f} {he:>12.1f}")
        bad = [(e, c) for e, c in run_code.starts if abs(e) > 20]
        print(f"drives that start more than 20 deg off their heading: {len(bad)} of {len(run_code.starts)}" + "".join(f"\n   {e:+.0f} deg: {c}" for e, c in bad))
        print(f"path: mean {sum(dev) / len(dev):.2f} in, p95 {sorted(dev)[int(.95 * len(dev))]:.2f} in, worst {max(dev):.2f} in")
    return rows, dev, code


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    start = None
    EZ = "--ez" in sys.argv
    if "--start" in sys.argv:
        i = sys.argv.index("--start")
        start = (float(sys.argv[i + 1]), float(sys.argv[i + 2]), {"up": 0, "right": 90, "down": 180, "left": 270}.get(sys.argv[i + 3], None) if not sys.argv[i + 3].lstrip("-").replace(".", "").isdigit() else float(sys.argv[i + 3]))
        args = [a for a in args if a not in sys.argv[i + 1:i + 4]]
    for path in args:
        for R in P.load(path):
            if R.replay:
                continue
            print(f"--- recording ({R.t[-1]:.1f} s)")
            check(R, start=start)

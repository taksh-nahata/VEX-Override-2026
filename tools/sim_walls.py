#!/usr/bin/env python3
"""Simulates the wall sensors: python tools/sim_walls.py [rec.csv] [--no-sim-convert]

Uses the real pieces: the sensor ports/positions in include/globals.hpp (from the CAD), the same solver as the firmware (path_to_auton.solve_pose),
the field walls, the goals and pins of the field picture (path_to_auton.GOALS / PINS), and a real recording's path. The V5 distance sensor's own spec is
the noise: range 20 to 2000 mm, about +-15 mm under 200 mm and about 5% above (VEX KB). It answers three things:
  1. START: how well do the wall readings find where the robot really stands, for the starts in the auton list (and the default one)?
  2. CONVERTER: record a path with readings made up from a known true start, run it through load() + convert(): does the start it prints match the truth?
  3. SNAP: drive the recording's path with odom that drifts, with and without the wall snap: how much closer do the stops get?
Everything made up here is marked ASSUMED."""
import contextlib, io, math, os, random, re, sys, tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import path_to_auton as P  # noqa: E402

NOMINAL = {"second auton (61.95, 8.25, 270)": (61.95, 8.25, 270.0), "first auton (66.9, 11, 270)": (66.9, 11.0, 270.0)}
PIN_R, CUP_R = 0.79, 1.57   # pins are 40 mm and cups 80 mm wide (the game manual, per the VEX forum). ASSUMED: which item sits where is not known, so each wall item is a pin or a cup at random
SNAP = dict(still_s=0.2, max_ips=3, max_dps=10, max_in=3, gain=0.5, max_off=25)   # the same numbers as src/subsystems/align.cpp


def firmware_sensors():
    txt = (HERE.parent / "include" / "globals.hpp").read_text()
    body = txt[txt.index("ALIGN_SENSORS[]"):]
    body = body[:body.index(";")]
    return [(float(x), float(y), float(d)) for port, x, y, d in re.findall(r"\{(\d+), ([-\d.]+), ([-\d.]+), ([-\d.]+)\}", body) if int(port) > 0]


def obstacles():
    out = [(x, y, float(re.search(r"([\d.]+)in", n).group(1)) / 2) for n, x, y in P.GOALS]
    return out + [(x, y, PIN_R) for x, y in P.PINS]


OBST = obstacles()
WALL_ITEMS = [i for i, (x, y, r) in enumerate(OBST) if max(abs(x), abs(y)) > 60]


def new_world(rng):   # each wall item is a pin or a cup this time
    for i in WALL_ITEMS:
        OBST[i] = (OBST[i][0], OBST[i][1], rng.choice((PIN_R, CUP_R)))


def cast_world(px, py, ang):
    t = P.cast(px, py, ang)
    dx, dy = math.sin(math.radians(ang)), math.cos(math.radians(ang))
    for cx, cy, r in OBST:
        ox, oy = cx - px, cy - py
        b = ox * dx + oy * dy
        if b <= 0:
            continue
        disc = b * b - (ox * ox + oy * oy - r * r)
        if disc >= 0 and 0 < b - math.sqrt(disc) < t:
            t = b - math.sqrt(disc)
    return t


def spec_err_mm(mm):   # the sensor's stated accuracy at this distance
    return 15.0 if mm < 200 else 0.05 * mm


def read(sensor, pose, rng, bias, k=1, walls_only=False):
    """One reading (median of k samples) in mm, -1 = nothing, like align.cpp raw_mm()."""
    h = math.radians(pose[2])
    px, py = pose[0] + sensor[0] * math.cos(h) + sensor[1] * math.sin(h), pose[1] - sensor[0] * math.sin(h) + sensor[1] * math.cos(h)
    d = (P.cast if walls_only else cast_world)(px, py, pose[2] + sensor[2]) * 25.4
    if d < 20 or d >= 2000:
        return -1
    e = spec_err_mm(d)
    v = sorted(d + bias + rng.gauss(0, e / 2) for _ in range(k))[k // 2]
    return -1 if v < 20 or v >= 2000 else round(v)


def readings_in(sensors, pose, rng, biases, k=1):
    return [read(s, pose, rng, biases[i], k) for i, s in enumerate(sensors)]


def new_biases(sensors, pose, rng):   # ASSUMED: each sensor is also off by a steady amount (a quarter of its spec) for the whole run
    return [rng.gauss(0, spec_err_mm(max(P.predict(s, pose), 0) * 25.4) / 4) for s in sensors]


def place(nom, sensors, rng):
    """ASSUMED: put by hand within 2 in and 3 deg of the nominal start, but never with a lens through a wall (the robot is stopped by it)."""
    while True:
        t = (nom[0] + rng.uniform(-2, 2), nom[1] + rng.uniform(-2, 2), nom[2] + rng.uniform(-3, 3))
        if all(P.predict(s, t) >= 0.9 for s in sensors):
            return t


def stats(v):
    v = sorted(v)
    return f"mean {sum(v) / len(v):5.2f}  p95 {v[int(len(v) * .95)]:5.2f}  max {v[-1]:5.2f}"


# ---------------------------------------------------------------- 1. the start
def test_start(sensors, label, n=1500):
    print(f"\n== START, sensors: {label}")
    for name, nom in NOMINAL.items():
        rng = random.Random(1)
        nom_reads = [P.predict(s, nom) for s in sensors]
        print(f"  {name}: sensors should read " + ", ".join(f"{v:.1f} in" + (" (INSIDE THE WALL)" if v < 0 else " (too far, not used)" if v >= P.MAX_USE else "") for v in nom_reads))
        if min(nom_reads) < 0:
            print("    this start puts a sensor's lens through the wall with this robot: not simulated")
            continue
        none, ok, pos, head, ex, ey = [], 0, [], [], [], []
        for _ in range(n):
            true = place(nom, sensors, rng)
            new_world(rng)
            r = [v / 25.4 if v > 0 else -1 for v in readings_in(sensors, true, rng, new_biases(sensors, true, rng), 5)]
            none.append(math.hypot(nom[0] - true[0], nom[1] - true[1]))
            got = P.solve_pose(sensors, r, nom)
            near = P.solve_pose(sensors, r, got[0] if got else nom, P.LANDMARKS, P.LM_GATE, P.LM_MAX_USE)   # what the converter does
            if near and (got is None or math.hypot(near[0][0] - got[0][0], near[0][1] - got[0][1]) < P.LM_MAX_MOVE): got = near
            if got and math.hypot(got[0][0] - nom[0], got[0][1] - nom[1]) <= P.MAX_START_SHIFT:
                ok += 1
                pos.append(math.hypot(got[0][0] - true[0], got[0][1] - true[1]))
                ex.append(abs(got[0][0] - true[0]))
                ey.append(abs(got[0][1] - true[1]))
                head.append(abs(got[0][2] - true[2]))
        print(f"    trusting the placement only: position error {stats(none)} in")
        print(f"    with the sensors ({ok / n:.0%} of starts found): position error {stats(pos) if pos else 'n/a'} in, heading error {stats(head) if head else 'n/a'} deg")
        if pos:
            print(f"      x error {stats(ex)} in\n      y error {stats(ey)} in")


# ---------------------------------------------------------------- 2. the converter
def firmware_file(R, S_true, sensors, rng, path):
    """Writes what the Brain would print for a push along R's path that really started at S_true (field frame)."""
    rec_id, lines = 4242, []
    pose0 = P.to_field(S_true, R.x[0], R.y[0], R.th[0])
    biases = new_biases(sensors, pose0, rng)
    sens = ",".join(f"{round(x * 10)},{round(y * 10)},{round(d * 10)}" for x, y, d in sensors)
    for body in (f"S,{rec_id},{sens}", f"K,{rec_id},0"):
        lines.append(f"{body}*{P.fletcher16(body):04X}")
    total = 0
    for i in range(R.n):
        fp = P.to_field(S_true, R.x[i], R.y[i], R.th[i])
        d = readings_in(sensors, fp, rng, biases, 1)
        body = f"D,{rec_id},{i},{round(R.t[i] * 1000)},{round(R.x[i] * 10)},{round(R.y[i] * 10)},{round(R.th[i] * 10)},{round(R.lift[i] * 100)},{R.claw[i] | R.tog[i] << 1 | R.grip[i] << 2}," + ",".join(map(str, d))
        cs = P.fletcher16(body)
        total += cs
        lines.append(f"{body}*{cs:04X}")
    Path(path).write_text(f"REC_BEGIN,{rec_id},{R.n}\n" + "\n".join(lines) + f"\nREC_END,{rec_id},{R.n},{total & 0xFFFF}\n")


def test_converter(R0, sensors, label):
    print(f"\n== CONVERTER, sensors: {label}  (the path of {R0.n} rows from the real recording, started from made-up true starts)")
    rng = random.Random(7)
    errs, headerrs, lost = [], [], 0
    for trial in range(8):
        nom = (61.95, 8.25, 270.0)
        S_true = place(nom, sensors, rng)
        fd, tmp = tempfile.mkstemp(suffix=".csv")
        os.close(fd)
        firmware_file(R0, S_true, sensors, rng, tmp)
        with contextlib.redirect_stdout(io.StringIO()):
            R = P.load(tmp)[0]
            code = P.convert(R, "sim_auton", start=nom)
        os.remove(tmp)
        m = re.search(r"\{\"sim_auton\", sim_auton, toggles::BLUE, \{([-\d.]+), ([-\d.]+), ([-\d.]+)\}\}", code)
        if not m or "measured with the wall sensors" not in code:
            lost += 1
            continue
        got = tuple(float(v) for v in m.groups())
        errs.append(math.hypot(got[0] - S_true[0], got[1] - S_true[1]))
        headerrs.append(abs(got[2] - S_true[2]))
    print(f"  start printed for the auton list vs the true start: {len(errs)} of 8 measured" + (f", {lost} fell back to the one you typed" if lost else ""))
    if errs:
        print(f"    position error {stats(errs)} in, heading error {stats(headerrs)} deg (the heading is held at what you typed: perpendicular sensors can't see it)")
    return code


# ---------------------------------------------------------------- 3. the snap
def snap_run(R, S_true, sensors, rng, drift_pct, heading_err, use_snap):
    """Odom error at every long stop of R's path. The odom drifts drift_pct of the distance driven, in one fixed direction (ASSUMED)."""
    ang = rng.uniform(0, 2 * math.pi)
    ex, ey = 0.0, 0.0
    biases = new_biases(sensors, P.to_field(S_true, R.x[0], R.y[0], R.th[0]), rng)
    still_since, snaps, rejected = None, 0, 0
    stops = []
    for i in range(1, R.n):
        dt = R.t[i] - R.t[i - 1] or 0.05
        step = math.hypot(R.x[i] - R.x[i - 1], R.y[i] - R.y[i - 1])
        ex += step * drift_pct * math.cos(ang)
        ey += step * drift_pct * math.sin(ang)
        moving = step / dt > SNAP["max_ips"] or abs(R.th[i] - R.th[i - 1]) / dt > SNAP["max_dps"]
        if moving:
            still_since = None
            continue
        still_since = R.t[i] if still_since is None else still_since
        if use_snap and R.t[i] - still_since >= SNAP["still_s"]:
            still_since = R.t[i]
            truth = P.to_field(S_true, R.x[i], R.y[i], R.th[i])
            prior = (truth[0] + ex, truth[1] + ey, truth[2] + heading_err)
            r = [v / 25.4 if v > 0 else -1 for v in readings_in(sensors, truth, rng, biases, 3)]
            for k, s in enumerate(sensors):   # a sensor that is not square to a wall reads garbage
                if abs(((prior[2] + s[2] + 45) % 90) - 45) > SNAP["max_off"]:
                    r[k] = -1
            got = P.solve_pose(sensors, r, prior)
            if got:
                dx, dy = (got[0][0] - prior[0]) * SNAP["gain"], (got[0][1] - prior[1]) * SNAP["gain"]
                if math.hypot(dx, dy) * 2 > SNAP["max_in"]:
                    rejected += 1
                else:
                    ex, ey, snaps = ex + dx, ey + dy, snaps + 1
    # error at the end of each standing-still stretch of 0.6 s or more (the key points)
    run = 0
    for i in range(1, R.n):
        still = math.hypot(R.x[i] - R.x[i - 1], R.y[i] - R.y[i - 1]) / ((R.t[i] - R.t[i - 1]) or 0.05) <= SNAP["max_ips"]
        run = run + 1 if still else 0
        if run == 12:
            stops.append(i)
    return stops, snaps, rejected, (ex, ey)


def test_snap(R, sensors, label, drift_pct=0.01):
    print(f"\n== SNAP, sensors: {label}  (odom drifts {drift_pct:.0%} of the distance driven; the path is the real recording)")
    S_true = (61.95, 8.25, 270.0)
    pts = [P.to_field(S_true, R.x[i], R.y[i], R.th[i]) for i in range(R.n)]
    out = [p for p in pts if max(abs(p[0]), abs(p[1])) > P.FIELD_HALF]
    if out:
        print(f"  note: {len(out)} of {R.n} rows of this recording leave the field when started from {S_true[:2]}: it was recorded from a different start. only the readings that exist are used")
    totals = {False: [], True: []}
    events = []
    for trial in range(40):
        for use in (False, True):
            rng = random.Random(100 + trial)
            ang_seed = rng.random()
            stops, snaps, rej, (ex, ey) = snap_run(R, S_true, sensors, random.Random(100 + trial), drift_pct, 1.0, use)
            totals[use].append(math.hypot(ex, ey))
            if use:
                events.append((snaps, rej))
    print(f"  odom error at the end of the run, no snap:   {stats(totals[False])} in")
    print(f"  odom error at the end of the run, with snap: {stats(totals[True])} in   ({sum(e[0] for e in events) / len(events):.1f} snaps and {sum(e[1] for e in events) / len(events):.1f} rejected per run)")


# ---------------------------------------------------------------- 4. the FIX at marked key points
FIX_SENSOR_IN = 0.8   # in: how far off one fix is believed to be (spec noise near a wall, the bias, pins vs cups)
FIX_BASE_IN = 0.3     # in: what the odom is believed to be off by even right after a fix


def test_fix(R, sensors, label, S_true, drift_pct=0.01, trials=300, kalman=True):
    """The generated code calls align::fix() at the key points you marked with the DOWN button while recording: it stands still there, reads the walls
    (walls first, then the pins / cups on them), and if that is within FIX_MAX_IN of where the odom thinks it is, sets the odom to it. The odom drifts
    drift_pct of the distance driven (ASSUMED, one fixed direction + a little random), every key point is marked."""
    stops, run = [], 0
    for i in range(1, R.n):
        still = math.hypot(R.x[i] - R.x[i - 1], R.y[i] - R.y[i - 1]) / ((R.t[i] - R.t[i - 1]) or 0.05) <= 3 and abs(R.th[i] - R.th[i - 1]) < 0.5
        run = run + 1 if still else 0
        if run == 12:
            stops.append(i)
    errs = {False: [[] for _ in stops], True: [[] for _ in stops]}
    kal = lambda dist_since: FIX_BASE_IN ** 2 + (FIX_DRIFT * dist_since) ** 2
    used = [0] * len(stops)
    for trial in range(trials):
        for use in (False, True):
            rng = random.Random(500 + trial)
            ang = rng.uniform(0, 2 * math.pi)
            new_world(rng)
            ex = ey = 0.0
            biases = new_biases(sensors, P.to_field(S_true, R.x[0], R.y[0], R.th[0]), rng)
            last, k, since = 0, 0, 0.0
            for si, i in enumerate(stops):
                dist = sum(math.hypot(R.x[j] - R.x[j - 1], R.y[j] - R.y[j - 1]) for j in range(last + 1, i + 1))
                last = i
                since += dist
                a = ang + rng.gauss(0, 0.3)
                ex += dist * drift_pct * math.cos(a)
                ey += dist * drift_pct * math.sin(a)
                if use:
                    truth = P.to_field(S_true, R.x[i], R.y[i], R.th[i])
                    prior = (truth[0] + ex, truth[1] + ey, truth[2] + rng.gauss(0, 1.0))
                    r = [v / 25.4 if v > 0 else -1 for v in readings_in(sensors, truth, rng, biases, 5)]
                    for q, sn in enumerate(sensors):   # not square to a wall: reads garbage
                        if abs(((prior[2] + sn[2] + 45) % 90) - 45) > SNAP["max_off"]:
                            r[q] = -1
                    got = P.solve_pose(sensors, r, prior)
                    near = P.solve_pose(sensors, r, got[0] if got else prior, P.LANDMARKS, P.LM_GATE, P.LM_MAX_USE)
                    if near and (got is None or math.hypot(near[0][0] - got[0][0], near[0][1] - got[0][1]) < P.LM_MAX_MOVE): got = near
                    if got and math.hypot(got[0][0] - prior[0], got[0][1] - prior[1]) <= 4 and any(0 < v < P.MAX_USE for v in r):
                        so = kal(since)
                        g = so / (so + FIX_SENSOR_IN ** 2) if kalman else 1.0   # Kalman gain: trust the sensor as much as the odom is doubted
                        ex, ey = ex + g * (got[0][0] - prior[0]), ey + g * (got[0][1] - prior[1])
                        since = since * (1 - g)   # the odom is trusted again as much as the gain took from the sensor
                        used[si] += 1
                errs[use][si].append(math.hypot(ex, ey))
    print(f"\n== FIX at every key point, sensors: {label}  (odom drifts {drift_pct:.0%} of the distance; {len(stops)} stops of the real path)")
    for si, i in enumerate(stops):
        t = P.to_field(S_true, R.x[i], R.y[i], R.th[i])
        a, b = sum(errs[False][si]) / trials, sum(errs[True][si]) / trials
        print(f"  stop {si} at field ({t[0]:6.1f}, {t[1]:6.1f}): odom error {a:4.2f} in -> {b:4.2f} with the fix ({used[si] / trials:.0%} of tries had a usable reading)")
    A = [e for v in errs[False] for e in v]; B = [e for v in errs[True] for e in v]
    print(f"  all stops: {sum(A) / len(A):.2f} in -> {sum(B) / len(B):.2f} in with the fix")


FIX_DRIFT = 0.015   # what the fix assumes the odom drifts per inch driven (it is only a trust setting)
FIX_START = (62.3, 6.0, 270.3)   # where the newest real recording (22897) really started, as the converter measured it


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    rec = Path(args[0]) if args else HERE.parent / "replay.csv"
    sens = firmware_sensors()
    print(f"sensors from globals.hpp (x, y, deg): {sens}")
    with contextlib.redirect_stdout(io.StringIO()):
        R = P.load(str(rec))[-1]
    test_start(sens, "back + right + left (globals.hpp)")
    test_converter(R, sens, "back + right + left")
    test_snap(R, sens, "back + right + left")
    for drift in (0.01, 0.03, 0.05):
        test_fix(R, sens, "back + right + left", FIX_START, drift)


if __name__ == "__main__":
    main()

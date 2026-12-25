#!/usr/bin/env python3
"""Turns a robot recording (rec_N.csv from the SD card) into autons.cpp lines.

  python path_to_auton.py rec.csv [more.csv ...] [function_name] [--start X Y DIR] [--max-speed 110] [--last] [--force]
  python path_to_auton.py --selftest
--map: score and pickup poses are computed from the field CAD (goals, pins) and the 8.56 in claw reach, not from where the recording stopped. Use it when the recording was made with the claw off or the robot was pushed into a goal.
--loose: the generated code uses the library's loose odom stops (quit within 1 / 3 in). The default is tight stops (0.25 / 0.75 in, auton::tight_stops): the 12-19 replays of the 4th auton stopped 2.4 and 3.2 in short with the loose ones.
REPLAY CHECK: a generated auton that starts with align::start() logs its own run. Run it, tap the brain screen (terminal open, capture to replay.csv), then
  python path_to_auton.py rec.csv replay.csv [name] --start ...   rebuilds the code from the recording and tells you where each stop really was
(the Brain won't log the run while a recording is still waiting to be printed).

--infer-start: with no wall sensors, finds the start from where the claw GRABBED things (the Brain logs a grip bit: the claw closed on something, its current spiked) by putting
every grab on the nearest pin / stack of the field grid, searching around the --start you gave. --claw X Y: where the claw closes with the lift low, inches right / forward of the odom center.
--start: where the robot starts on the field map, X Y in inches from the field center (+x right, +y up) and DIR = up/right/down/left or degrees
(0 = up the map, clockwise). With it, every pickup and score is snapped onto the real pin / goal positions (field layout in PINS / GOALS below).
More readings: record the same auton several times and tap the brain screen after each; every complete recording in the files is one reading and
they are averaged key point by key point (--last uses only the newest). The Brain prints each recording twice, and a few lost rows are filled in.

Recording: run  pros terminal --output rec.csv  on the computer (the controller's USB port works, so the robot can roam free). Put the robot
at the start pose, press R1 + R2 together on the controller, push or drive it through the auton, and pause about 1 second at every important point
(a goal, a pickup, a spot where it has to face a certain way). WALL SENSORS: people stand next to the robot while it is pushed, so while recording the sensors only log at marks. The Brain takes the START reading by itself 3 s after
R1 + R2 (step back, keep the robot still until the double buzz). DOWN takes another one: press it at key points near a wall and the converter prints what the walls say
about the odom there (// mark lines), the real measurement of the odom drift.
Press R1 + R2 again: the data is printed to the terminal. Close the terminal. Claw and lift actions
count as key points by themselves. Everything between key points is filtered into a few waypoints, so the wobble of pushing it by hand
does not matter.
"""
import csv
import math
import re
import sys
from pathlib import Path

DWELL_S = 0.6                 # standing still this long makes a key point
STILL_R, STILL_DEG, STILL_MERGE_IN = 1.0, 4.0, 1.5   # in / deg: staying inside this for DWELL_S = standing still; two pauses this close and under 2 s apart are one
TURN_MIN = 15                 # degrees of turning in place that count as a turn
RDP_EPS = 1.0                 # in: wiggle in the path smaller than this is thrown away (fidelity.py: 2.0 let the code stray 1.8 in from the path you pushed)
HEADING_MIN = 12              # degrees: an end heading further than this from the travel direction becomes a boomerang end
SLOW_DIST, SLOW_SPEED = 8.0, 35   # a pickup is approached fast, then the last SLOW_DIST inches at SLOW_SPEED
SCORE_SPEED = 90              # speed into a goal
LIFT_AFTER_IN = 4             # in: a lift raise during a drive starts after the robot has gone this far (past its speed-up)
LIFT_STEP = 1.5              # in: lift changes smaller than this are ignored
TURN_SPEED = 100
TURN_WAIT = "chassis.pid_wait();"   # a turn is waited out until it has settled. pid_wait_quick_chain() lets the next move start while the turn is still up to 5 deg off and swinging: the drive then starts with a heading error and wobbles
TURN_FIX = 20                 # degrees: a drive that starts this far from the way it has to go first turns in place (you can curve out of a stop by hand, the robot's path-follower can't do it reliably)


def wrap(a):
    return (a + 180) % 360 - 180


def num(v, step=0.1):
    s = f"{round(v / step) * step:.1f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def smooth(a, w=5):
    h = w // 2
    return [sum(a[max(0, i - h):i + h + 1]) / len(a[max(0, i - h):i + h + 1]) for i in range(len(a))]


class Rec:
    def __init__(self, rows):
        self.t = [r[0] / 1000 for r in rows]
        th, last = [], 0
        for r in rows:   # unwrap the heading so a turn through 180 is not a jump
            last = r[3] if not th else th[-1] + wrap(r[3] - th[-1])
            th.append(last)
        self.x, self.y, self.th = smooth([r[1] for r in rows]), smooth([r[2] for r in rows]), smooth(th)
        lift = []
        for r in rows:   # a lift reading far out of range (sensor sees nothing) keeps the last good one
            lift.append(r[4] if r[4] < 60 or not lift else lift[-1])
        self.lift = lift
        self.claw = [int(r[5]) & 1 for r in rows]          # bit 0: claw closed
        self.tog = [(int(r[5]) >> 1) & 1 for r in rows]    # bit 1: a toggle is spinning (newer firmware)
        self.grip = [(int(r[5]) >> 2) & 1 for r in rows]   # bit 2: the claw closed ON something (its motor current spiked), not on air (newer firmware)
        self.mark = [(int(r[5]) >> 3) & 1 for r in rows]   # bit 3: a deliberate wall sensor reading (DOWN while recording). once a recording has any, the sensors are only trusted on those rows
        self.d = [[int(v) for v in r[6:]] for r in rows]   # the wall distance sensors in mm (-1 = nothing); empty with the older firmware
        self.sensors = None                                # where they sit on the robot: [(x, y, deg)], printed by the Brain
        self.replay = False                                # True: the robot's own log of an auton run, not a recording you pushed around
        self.n = len(rows)

    def dist(self, i, j):
        return math.hypot(self.x[i] - self.x[j], self.y[i] - self.y[j])

    def pose(self, a, b):   # average pose over a standing-still range
        c = b - a + 1
        return (sum(self.x[a:b + 1]) / c, sum(self.y[a:b + 1]) / c, sum(self.th[a:b + 1]) / c)

    def lift_at(self, a, b=None):
        v = sorted(self.lift[a:(b if b is not None else a) + 1])
        return v[len(v) // 2]


FORCE = False   # --force: convert even if rows are missing


def fletcher16(b):
    x = y = 0
    for ch in b.encode():
        x = (x + ch) % 255
        y = (y + x) % 255
    return y << 8 | x


def line_ok(body, cs):   # 4 hex digits = Fletcher-16 (current firmware), 2 = the old plain sum (older captures)
    v = int(cs, 16)
    return fletcher16(body) == v if len(cs) == 4 else sum(body.encode()) & 0xFF == v


def linktest(path):
    """The Brain's one-time link test (tap the brain screen with nothing recorded): the same 200 rows at several speeds, id = the gap in ms
    (+1000 = blocking writes). Says which speeds lost nothing."""
    got, total = {}, {}
    for line in open(path, errors="ignore"):
        line = line.strip()
        if line.startswith("REC_END") and line.count(",") == 3:
            f = line.split(",")
            if f[1].isdigit() and f[3].isdigit():
                total[int(f[1])] = int(f[3])
        if not line.startswith("D,") or "*" not in line:
            continue
        body, _, cs = line.rpartition("*")
        try:
            if line_ok(body, cs):
                f = body.split(",")
                got.setdefault(int(f[1]), set()).add(int(f[2]))
        except ValueError:
            pass
    clean = []
    for rid in sorted(got, key=lambda r: (r // 1000, -(r % 1000))):
        gap, blk = rid % 1000, rid >= 1000
        ok = len(got[rid]) == 200
        print(f"gap {gap:>2} ms{', blocking writes' if blk else '':<17}: {len(got[rid])}/200 rows" + ("  ok" if ok else "  LOST DATA"))
        if ok:
            clean.append((gap, blk))
    if not got:
        print("no test data in that file: the terminal has to be open BEFORE you tap the brain screen, with nothing recorded")
    elif clean:
        best = min(clean)
        print(f"fastest that lost nothing: {best[0]} ms per row" + (" with blocking writes" if best[1] else "") + ". tell Claude, it sets LINE_GAP_MS (and the blocking mode) to match")
    else:
        print("every speed lost data: the link is the problem (try the Brain's own USB port instead of the controller's)")


def load(path):
    """The robot prints lines like  D,<recording id>,<row>,<t_ms>,<x*10>,<y*10>,<theta*10>,<lift*100>,<claw>*<checksum>.  Every line stands on its
    own, so lines the USB link drops or garbles are simply skipped, and every print in the file is merged: tap the brain screen again and the
    holes fill in. The newest recording in the file is used once it has all its rows."""
    groups, expect, totals, css, sensors, kinds = {}, {}, {}, {}, {}, {}
    for line in open(path, errors="ignore"):
        line = line.strip()
        if line.startswith("K,") and "*" in line:   # K,<id>,<1 = a replay of an auton>
            body, _, cs = line.rpartition("*")
            try:
                if line_ok(body, cs):
                    f = body.split(",")
                    kinds[int(f[1])] = int(f[2])
            except ValueError:
                pass
            continue
        if line.startswith("S,") and "*" in line:   # the sensors' places on the robot: S,<id>,x,y,deg,x,y,deg,... (times 10)
            body, _, cs = line.rpartition("*")
            try:
                if line_ok(body, cs):
                    f = body.split(",")
                    v = [int(a) / 10 for a in f[2:]]
                    sensors[int(f[1])] = [tuple(v[i:i + 3]) for i in range(0, len(v) - 2, 3)]
            except ValueError:
                pass
            continue
        if line.startswith("REC_BEGIN") or line.startswith("REC_END"):
            f = line.split(",")
            if len(f) in (3, 4) and f[1].isdigit() and f[2].isdigit():
                expect[int(f[1])] = int(f[2])
                if len(f) == 4 and f[3].isdigit() and line.startswith("REC_END"):
                    totals[int(f[1])] = int(f[3])   # the sum of every row's checksum: proves the merge is exact
            continue
        if not line.startswith("D,") or "*" not in line:
            continue
        body, _, cs = line.rpartition("*")
        try:
            if not line_ok(body, cs):
                continue   # garbled
            f = body.split(",")
            rid, idx, t, x, y, th, lift, claw = (int(v) for v in f[1:9])
            extra = [int(v) for v in f[9:]]   # the wall sensors (new firmware), none in older captures
        except (ValueError, UnicodeEncodeError):
            continue
        groups.setdefault(rid, {})[idx] = [t, x / 10, y / 10, th / 10, lift / 100, claw] + extra
        css.setdefault(rid, {})[idx] = int(cs, 16)
    if not groups:
        return [load_plain(path)]
    recs = []
    for rid in groups:   # in the order they appear in the file = oldest first (the id is the Brain's clock since it booted, so a reboot makes a newer recording's id SMALLER). every complete recording is one reading
        if rid in (3, 6, 12, 25, 1001, 1003, 1006) and expect.get(rid) == 200:   # the one-time link test: 200 made-up rows, ids are its print speeds. not a recording
            continue
        got, n = groups[rid], expect.get(rid)
        n = n if n else max(got) + 1   # a card file starts with REC_BEGIN,id,0: the count is not known yet
        missing = [i for i in range(n) if i not in got]
        print(f"// recording {rid}: {len(got)} of {n} rows arrived" + (f", {len(missing)} missing" if missing else ""))
        if not missing and rid in totals:
            ok = sum(css[rid].values()) & 0xFFFF == totals[rid]
            print("// verified: every row matches the Brain's own total, nothing lost or changed" if ok else
                  "// WARNING: all rows arrived but the Brain's total does not match: a damaged row slipped through. print it again")
        filled = fill_holes(got, n, missing)
        if filled is None:   # a hole too big to guess across
            print(f"// WARNING: recording {rid} is missing {len(missing)} rows in long stretches (first: row {missing[0]}); print it again with the terminal open to fill them in")
            if not FORCE:
                continue
            rows = [got[i] for i in sorted(got)]
        else:
            rows = filled
        if len(rows) >= 10:
            rec = Rec(rows)
            rec.sensors = sensors.get(rid)
            rec.replay = kinds.get(rid) == 1
            recs.append(rec)
    if not recs:
        sys.exit("no complete recording in that file: tap the brain screen again with the terminal still open (every print fills in more), or run with --force")
    return recs


def fill_holes(got, n, missing, max_run=3, max_frac=0.05):
    """A few single rows lost by the USB link are guessed from the rows around them (20 rows a second: three in a row is 0.15 s, the robot
    barely moves). Longer holes, or more than 5% missing, are not guessed: returns None."""
    if len(missing) > max_frac * n:
        return None
    rows = []
    for i in range(n):
        if i in got:
            rows.append(got[i])
            continue
        a = max((j for j in got if j < i), default=None)
        b = min((j for j in got if j > i), default=None)
        if a is None or b is None:   # the first or last rows: copy the nearest one
            j = b if a is None else a
            if j is None or abs(i - j) > max_run:
                return None
            rows.append(list(got[j]))
            continue
        if b - a - 1 > max_run:
            return None
        f = (i - a) / (b - a)
        pa, pb = got[a], got[b]
        rows.append([pa[k] + f * (pb[k] - pa[k]) for k in range(5)] + [pa[5]] + pa[6:])
    return rows


def load_plain(path):   # the older print format: plain CSV rows
    blocks, rows, expect, begun = [], [], None, False   # a capture can hold several prints of the data: the last complete one is used
    for line in open(path, errors="ignore"):   # a pros terminal capture has other lines around the data, those are skipped
        line = line.strip()
        if line.startswith("REC_BEGIN"):
            rows, begun = [], True
            expect = int(line.split(",")[1]) if "," in line and line.split(",")[1].isdigit() else None
            continue
        if line.startswith("REC_END"):
            n = int(line.split(",")[1]) if "," in line and line.split(",")[1].isdigit() else None
            blocks.append((rows, expect if begun else None, n))   # no REC_BEGIN seen = the terminal started late: a partial block
            rows, begun, expect = [], False, None
            continue
        try:
            v = [float(p) for p in line.split(",")]
        except ValueError:
            continue
        if len(v) == 6 and all(math.isfinite(x) for x in v) and (not rows or v[0] > rows[-1][0]):   # a garbled line can't go backwards in time
            rows.append(v)
    ok = [b for b in blocks if b[1] is not None and len(b[0]) == b[1] == b[2]]
    if ok:
        rows = ok[-1][0]
    elif blocks:
        rows = blocks[-1][0]
        if blocks[-1][1] is None:
            print(f"// WARNING: this capture starts in the middle of the data ({len(rows)} rows): the terminal was started too late. start it first, then tap the brain screen")
        else:
            print(f"// WARNING: the last print has {len(rows)} rows but should have {blocks[-1][1]}: some lines were lost. tap the brain screen again to get a clean copy")
    else:
        print("// WARNING: no REC_BEGIN/REC_END in that file (the terminal started late or stopped early). using whatever rows are there")
    gaps = sum(1 for a, b in zip(rows, rows[1:]) if b[0] - a[0] > 150)
    if gaps:
        print(f"// WARNING: {gaps} gaps in the recording, the code around them may be wrong")
    if len(rows) < 10:
        sys.exit("that recording is too short to use")
    return Rec(rows)


def still_runs(R):
    """Standing still = the robot stays inside STILL_R inches and STILL_DEG degrees of where the pause began for DWELL_S. (A speed threshold missed
    slow pushing: 13 in at 2 in/s counted as one long pause and the drive vanished from the code.) Pauses that are a nudge apart are one pause."""
    n = R.n
    runs, i = [], 0
    while i < n:
        j = i
        while j + 1 < n and R.dist(j + 1, i) <= STILL_R and abs(R.th[j + 1] - R.th[i]) <= STILL_DEG:
            j += 1
        if R.t[j] - R.t[i] >= DWELL_S or i == 0 or j == n - 1:
            if runs and math.hypot(R.x[i] - R.x[runs[-1][1]], R.y[i] - R.y[runs[-1][1]]) <= STILL_MERGE_IN and abs(R.th[i] - R.th[runs[-1][1]]) <= 2 * STILL_DEG \
                    and R.t[i] - R.t[runs[-1][1]] < 2.0:
                runs[-1] = (runs[-1][0], j)
            else:
                runs.append((i, j))
            i = j + 1
        else:
            i += 1
    return runs


def keypoints(R):
    n = R.n
    runs = still_runs(R)
    kps = [{"a": a, "b": b, "still": True, "events": []} for a, b in runs]
    if not kps or kps[0]["a"] != 0:
        kps.insert(0, {"a": 0, "b": 0, "still": True, "events": []})
    if kps[-1]["b"] != n - 1:
        kps.append({"a": n - 1, "b": n - 1, "still": True, "events": []})
    pad = max(1, int(0.4 / ((R.t[-1] - R.t[0]) / n)))
    def put(ev):
        i = ev[0]
        near = next((k for k in kps if k["a"] - pad <= i <= k["b"] + pad), None)
        if near:
            near["events"].append(ev)
        else:
            kps.append({"a": i, "b": i, "still": False, "events": [ev]})
    for i in range(1, n):   # claw changes: they belong to the key point they happen at, or make their own
        if R.claw[i] != R.claw[i - 1]:
            put((i, "close" if R.claw[i] else "open"))
    flip_at = -10 ** 9
    for i in range(1, n):   # a toggle starting to spin = one flip. spinning again within 2 s is the same flip
        if R.tog[i] and not R.tog[i - 1] and R.t[i] - flip_at > 2:
            put((i, "toggle"))
            flip_at = R.t[i]
    kps.sort(key=lambda k: k["a"])
    # a claw close that starts a long drive before the next stop is the claw pulling in on its way TO a stack: the grab happens where the robot
    # stops next, not where the button was pressed (the generated code would drive to the button spot, grab nothing there and drive on)
    for k in range(1, len(kps) - 1):
        close = [e for e in kps[k]["events"] if e[1] == "close"]
        nxt = next((j for j in range(k + 1, len(kps)) if kps[j]["still"]), None)
        if close and nxt is not None and not any(e[1] == "open" for j in range(k + 1, nxt + 1) for e in kps[j]["events"]) \
                and R.dist(kps[k]["b"], kps[nxt]["a"]) > 8 and R.t[kps[k]["b"]] - R.t[close[0][0]] < 0.6:   # it drives off right after pressing close
            kps[k]["events"] = [e for e in kps[k]["events"] if e[1] != "close"]
            kps[nxt]["events"] += close
    return kps


def rdp(pts, eps):
    if len(pts) < 3:
        return pts
    (x0, y0), (x1, y1) = pts[0], pts[-1]
    L = math.hypot(x1 - x0, y1 - y0) or 1e-9
    d, k = max((abs((x1 - x0) * (y0 - y) - (x0 - x) * (y1 - y0)) / L, i) for i, (x, y) in enumerate(pts[1:-1], 1))
    if d <= eps:
        return [pts[0], pts[-1]]
    return rdp(pts[:k + 1], eps)[:-1] + rdp(pts[k:], eps)


def bearing(p, q):   # degrees, 0 = +y (forward), clockwise positive, like the odom heading
    return math.degrees(math.atan2(q[0] - p[0], q[1] - p[1]))


# Field layout at the start of auton: inches from the field center, +x right, +y up, as on the planner map. The numbers are the
# 600 / 1200 / 1745 mm grid from EZPATH's src/game/games/override.ts (it matches the planner screenshot; the manual's Appendix A only has them in
# pictures). Its 20 pin/cup spots are a "representative" layout: CHECK against the real field setup. The 4 clusters (-24,24 / 24,-24 / -48,48 / 48,-48)
# are the cluster centers. Toggles are not snapped.
A, B, C = 23.32, 46.64, 68.63   # the field CAD (Field Assembly.step, 2026-12-19): stacks every 23.32 in, goals at 46.64, a wall item's middle 68.63 (its depth 3.15 against the 70.2 wall)
PINS = [(-A, C), (A, C), (-B, B), (B, B), (-C, A), (-A, A), (0, A), (A, A), (C, A),
        (-A, 0), (A, 0), (-C, -A), (-A, -A), (0, -A), (A, -A), (C, -A), (-B, -B), (B, -B), (-A, -C), (A, -C)]
GOALS = [("center goal 8.7in", 0, 0), ("neutral goal 5.8in", -A, B), ("neutral goal 5.8in", -B, A),
         ("neutral goal 5.8in", A, -B), ("neutral goal 5.8in", B, -A), ("blue alliance goal 3.25in", A, B),
         ("blue alliance goal 3.25in", B, A), ("red alliance goal 3.25in", -A, -B), ("red alliance goal 3.25in", -B, -A)]
LEAD_IN = 8.0   # in: the straight last leg into a pickup/score
SCORE_DEEPER = 1.5   # in: a score goes this much further in than the claw tip over the goal centre; the robot CAD (goal_overlap) says the body touches the goal at 2.0 (12-21 run14: 'go in more')
PICKUP_DEEPER = 6.0   # in: 12-21 run12 reached the planned point exactly on heading and still missed the second pin by ~3 in (1.5 -> 4.5)
CLAW_REACH = 8.56   # in, robot center to the claw's grip point (the full-robot CAD). --map uses it instead of learning it from the recording: a recording made with the claw off says nothing about it
REACH_WINDOW, SIDE_WINDOW, MAX_SHIFT = (2, 20), 6, 6   # in: an element counts if it is this far ahead of the robot center, this close to its line, and snapping moves it no more than MAX_SHIFT


def to_field(st, x, y, th):   # recording frame (0,0,0 = the start pose) -> field frame. st = (x, y, heading): heading 0 = up the map, clockwise positive
    h = math.radians(st[2])
    return (st[0] + x * math.cos(h) + y * math.sin(h), st[1] - x * math.sin(h) + y * math.cos(h), st[2] + th)


def from_field(st, fx, fy):
    h, dx, dy = math.radians(st[2]), fx - st[0], fy - st[1]
    return (dx * math.cos(h) - dy * math.sin(h), dx * math.sin(h) + dy * math.cos(h))


def ahead(st, pose, p):   # how far p is in front of the robot, and to the side (+ = right), along the robot's heading
    fx, fy, fh = to_field(st, *pose)
    h = math.radians(fh)
    dx, dy = p[0] - fx, p[1] - fy
    return dx * math.sin(h) + dy * math.cos(h), dx * math.cos(h) - dy * math.sin(h)


# WALL SENSORS. The same solver as src/subsystems/align.cpp (keep them the same): the field is a square, a sensor's reading is a ray cast against the 4
# walls, and the pose that best explains the readings (held near the prior) is the true one. Used on the readings at the start of every recording:
# the robot is never put on the start spot exactly, and this finds where it really was, so the pickups snap to the right place and several readings
# can be put in one frame.
FIELD_HALF = 70.2     # in, half of the 140.4 in inside wall-to-wall (portable perimeter; 140.5 for the metal one)
GATE, RMS_OK, HOLD = 12, 1.5, (1e-4, 1e-4, 0.1)   # HOLD: how hard x, y, heading are held to the expected pose. heading is held hard: a left and a right sensor face opposite ways along one line, so together they cannot see heading (it only shows up as noise in y), and the IMU knows it far better
# THE WALL ITEMS, from the field CAD (Field Assembly.step, 2026-12-19). Each of the 8 spots (23.32 in either side of a wall's middle) is a block of 3 cups, 9.48 in wide and 3.15
# deep, 0 to 6.48 in tall, with a PIN (3.16 wide, 3.02 deep, 3.35 to 9.84 in tall) on the middle cup. A sensor sees whichever is at its height, so each item is a box with a height.
# The 4 corner match loaders are boxes too. (x0, x1, y0, y1, z0, z1), inches from the field center, z from the floor.
def _wall_boxes():
    out, H = [], 70.2
    for nx, ny in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        tx, ty = -ny, nx
        for c in (-23.32, 23.32):
            for depth, width, z0, z1 in ((3.15, 9.48, 0.0, 6.48), (3.02, 3.16, 3.35, 9.84)):
                p1 = (nx * H + tx * (c - width / 2), ny * H + ty * (c - width / 2))
                p2 = (nx * (H - depth) + tx * (c + width / 2), ny * (H - depth) + ty * (c + width / 2))
                out.append((min(p1[0], p2[0]), max(p1[0], p2[0]), min(p1[1], p2[1]), max(p1[1], p2[1]), z0, z1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            out.append((min(sx * 66.46, sx * 70.2), max(sx * 66.46, sx * 70.2), min(sy * 56.35, sy * 61.18), max(sy * 56.35, sy * 61.18), 0.0, 14.1))
    return out


WALL_ITEMS = _wall_boxes()
LANDMARKS = WALL_ITEMS   # what solve_pose is given as "circles" for the start solve
FLOOR_Z = 1.24   # the robot CAD's z = 0 is 1.24 in above the floor (its lowest point, the wheel bottoms, is at -1.24)
SENSOR_Z = {180: 3.10 + FLOOR_Z, 90: 6.05 + FLOOR_Z, 270: 6.05 + FLOOR_Z}   # lens height above the floor by the way the sensor faces (the CAD); the side sensors clear the cups (6.48) and see the pins
LM_GATE, LM_MAX_USE, LM_MAX_MOVE = 4, 25, 4   # in: with the pose already close, a reading must match a landmark within 4 in, and one up to 25 in away is used
MAX_USE = 20   # in: a reading farther than this is not used. the sensor is about +-15 mm under 200 mm but about 5% above it (3 in at 60 in), worse than the odom
MAX_START_SHIFT, MAX_START_TURN = 10, 12   # a bigger error than this is not believed or corrected


def cast(px, py, ang, circles=(), z=3.0):
    a, t = math.radians(ang), 1e9
    dx, dy = math.sin(a), math.cos(a)
    for c in circles:
        if len(c) == 6:   # a box (x0, x1, y0, y1, z0, z1): the ray hits it if the sensor is at its height
            x0, x1, y0, y1, z0, z1 = c
            if not z0 <= z <= z1:
                continue
            lo, hi = -1e9, 1e9
            for p0, d0, a0, a1 in ((px, dx, x0, x1), (py, dy, y0, y1)):
                if abs(d0) < 1e-9:
                    if p0 < a0 or p0 > a1:
                        lo, hi = 1e9, -1e9
                else:
                    u, v = (a0 - p0) / d0, (a1 - p0) / d0
                    lo, hi = max(lo, min(u, v)), min(hi, max(u, v))
            if lo > 0 and lo <= hi:
                t = min(t, lo)
            continue
        cx, cy, r = c   # a circle (the goals and pins of sim_walls.py)
        ox, oy = cx - px, cy - py
        b = ox * dx + oy * dy
        cross2 = ox * ox + oy * oy - b * b
        if b > 0 and cross2 < r * r: t = min(t, b - math.sqrt(max(r * r - cross2, 0.0)))
    if dx > 1e-9: t = min(t, (FIELD_HALF - px) / dx)
    elif dx < -1e-9: t = min(t, (-FIELD_HALF - px) / dx)
    if dy > 1e-9: t = min(t, (FIELD_HALF - py) / dy)
    elif dy < -1e-9: t = min(t, (-FIELD_HALF - py) / dy)
    return t


def predict(s, p, circles=()):   # what a sensor s = (x, y, deg) on the robot reads at field pose p = (x, y, heading)
    h = math.radians(p[2])
    return cast(p[0] + s[0] * math.cos(h) + s[1] * math.sin(h), p[1] - s[0] * math.sin(h) + s[1] * math.cos(h), p[2] + s[2], circles, SENSOR_Z.get(int(round(s[2])) % 360, 3.0 + FLOOR_Z))


def solve_pose(sensors, r, prior, circles=(), gate=None, max_use=None):
    """sensors: [(x, y, deg)], r: readings in inches (<= 0 = nothing). circles: landmarks the rays can hit besides the walls. Returns ((x, y, heading), rms in) or None."""
    gate, max_use = gate or GATE, max_use or MAX_USE
    use = [i for i in range(len(sensors)) if 0 < r[i] < max_use and abs(r[i] - predict(sensors[i], prior, circles)) < gate]
    if not use:
        return None
    p = list(prior)
    for _ in range(15):
        A = [[0.0] * 4 for _ in range(3)]
        for i in use:
            e = r[i] - predict(sensors[i], p, circles)
            J = [(predict(sensors[i], [p[j] + (1e-3 if j == k else 0) for j in range(3)], circles) - predict(sensors[i], p, circles)) / 1e-3 for k in range(3)]
            for a in range(3):
                for b in range(3):
                    A[a][b] += J[a] * J[b]
                A[a][3] += J[a] * e
        for a in range(3):
            A[a][a] += HOLD[a]
            A[a][3] -= HOLD[a] * (p[a] - prior[a])
        for c in range(3):
            m = max(range(c, 3), key=lambda a: abs(A[a][c]))
            A[c], A[m] = A[m], A[c]
            if abs(A[c][c]) < 1e-12:
                return None
            for a in range(c + 1, 3):
                f = A[a][c] / A[c][c]
                A[a] = [A[a][b] - f * A[c][b] for b in range(4)]
        d = [0.0] * 3
        for a in (2, 1, 0):
            d[a] = (A[a][3] - sum(A[a][b] * d[b] for b in range(a + 1, 3))) / A[a][a]
        d = [max(-2.0, min(2.0, v)) for v in d]   # small steps: a reading that flips between a landmark and the wall must not throw it across the field
        p = [p[j] + d[j] for j in range(3)]
        if sum(abs(v) for v in d) < 1e-4:
            break
    rms = math.sqrt(sum((r[i] - predict(sensors[i], p, circles)) ** 2 for i in use) / len(use))
    return (tuple(p), rms) if rms < RMS_OK else None


START_SEARCH_IN, START_SEARCH_DEG, GRID_IN, GRID_DEG, CAP_IN = 10, 0, 0.5, 2, 3   # same as align.cpp solve_start_wide


START_SIDE_SENSORS = False   # same as align.cpp: the start is solved from the back sensor only (the side ones see cup edges)


def solve_start_wide(sensors, r, prior):
    r = [v if START_SIDE_SENSORS or s[2] == 180.0 else -1 for s, v in zip(sensors, r)]
    """The start of a robot put down by hand: every pose on a grid around the expected one is scored by how well the walls and the pins/cups on them explain the readings
    (a reading that matches nothing costs a fixed amount), the best is refined. Same as align.cpp. Returns ((x, y, heading), rms) or None."""
    best, best_c = tuple(prior), 1e18
    n = int(round(START_SEARCH_IN / GRID_IN))
    m = int(round(START_SEARCH_DEG / GRID_DEG))   # 0: heading is not searched, see HOLD
    for ix in range(-n, n + 1):
        for iy in range(-n, n + 1):
            for ih in range(-m, m + 1):
                dx, dy, dh = ix * GRID_IN, iy * GRID_IN, ih * GRID_DEG
                p = (prior[0] + dx, prior[1] + dy, prior[2] + dh)
                c = 0.002 * (dx * dx + dy * dy + dh * dh)
                for i, s in enumerate(sensors):
                    if 0 < r[i] < LM_MAX_USE:
                        e = r[i] - predict(s, p, LANDMARKS)
                        c += min(e * e, CAP_IN * CAP_IN)
                if c < best_c:
                    best_c, best = c, p
    inl = sum(1 for i, s in enumerate(sensors) if 0 < r[i] < LM_MAX_USE and abs(r[i] - predict(s, best, LANDMARKS)) < 1.5)
    if inl >= 1:
        g = solve_pose(sensors, r, best, LANDMARKS, LM_GATE, LM_MAX_USE)
        if g:
            return g
    return solve_pose(sensors, r, prior)


def mark_groups(R):
    """[(first row, last row)] of every sensor mark (a deliberate reading, DOWN on the controller while recording)."""
    out, i = [], 0
    while i < R.n:
        if R.mark[i]:
            j = i
            while j + 1 < R.n and R.mark[j + 1]:
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def read_rows(R, a, b):
    """The wall readings over rows a..b in inches (the median of each sensor), -1 = that sensor saw nothing on most of them."""
    rows = R.d[a:b + 1]
    r = []
    for s in range(len(R.sensors)):
        v = sorted(x[s] for x in rows if x[s] > 0)
        r.append(v[len(v) // 2] / 25.4 if len(v) * 2 > len(rows) else -1)
    return r


def true_start(R, prior):
    """Where the recording really started, from the wall sensors in its first rows (or, when the recording has marks, from the mark taken at the start:
    people stand next to the robot while it is pushed, so only the deliberate readings count). Returns (pose, note); pose is None if it can't be told."""
    if not R.sensors or not R.d or not R.d[0] or all(v < 0 for row in R.d for v in row):   # no sensors fitted: every reading is -1
        return None, "no wall sensor data in the recording"
    marks = [g for g in mark_groups(R) if R.dist(g[0], 0) <= 1.5 and abs(R.th[g[0]] - R.th[0]) <= 4]   # the marks taken before it moved (the one the Brain takes by itself 3 s in, and any DOWN)
    if mark_groups(R) and not marks:
        return None, "the recording has sensor marks but none at the start (it moved before the start reading): stand clear and keep it still for 4 s after R1 + R2, or press DOWN at the start"
    if marks:
        best = None
        for a, b in marks:   # several start readings: the one whose sensors agree with each other best (a person's leg in one of them would not)
            rr = read_rows(R, a, b)
            g = solve_start_wide(R.sensors, rr, prior)
            if g and (best is None or g[1] < best[0]):
                best = (g[1], rr)
        r = best[1] if best else read_rows(R, *marks[0])
    else:
        k = next((i for i in range(R.n) if R.dist(i, 0) > 0.5 or abs(R.th[i] - R.th[0]) > 2), R.n)   # the rows before it started moving
        r = read_rows(R, 0, max(3, min(k, 20)) - 1)
    got = solve_start_wide(R.sensors, r, prior)
    if got is None:
        return None, "the wall sensors did not give a consistent start (blocked, or the robot is not near where you said)"
    p, rms = got
    off, turn = math.hypot(p[0] - prior[0], p[1] - prior[1]), wrap(p[2] - prior[2])
    if off > MAX_START_SHIFT or abs(turn) > MAX_START_TURN:
        return None, f"the wall sensors put the start {off:.1f} in / {turn:.0f} deg from the one you gave: not believed"
    return p, f"start measured with the wall sensors: {off:.1f} in and {turn:+.1f} deg from the one you gave (readings agree within {rms:.2f} in)"


NAMES = {0: 'front', 90: 'right', 180: 'back', 270: 'left'}


CAD_SENSORS = [(0.25, -6.91, 180.0), (8.21, -6.54, 90.0), (-8.02, -6.60, 270.0)]   # globals.hpp ALIGN_SENSORS: used when a recording does not carry its own
FIX_OFF_DEG = 25   # a sensor more than this far from square to a wall reads garbage


def fixable(R, st, pose):
    """Can the wall sensors read something useful at this key point (a wall within MAX_USE in, the sensor square to it)? Then the generated code calls align::fix() there."""
    f = to_field(st, *pose)
    for sx, sy, sd in (R.sensors or CAD_SENSORS):
        if abs(((f[2] + sd + 45) % 90) - 45) > FIX_OFF_DEG:
            continue
        if 0.8 < predict((sx, sy, sd), f) < MAX_USE:
            return True
    return False


def mark_report(R, st):
    """The marks after the start: what the wall sensors say about the odom at that key point. Printed only (comments): it is the real measurement of how far the odom
    drifts, which says whether correcting the odom while the auton runs would help. Returns the comment lines."""
    out = []
    for g, (a, b) in enumerate(mark_groups(R)[1:], 1):
        prior = to_field(st, *R.pose(a, b))
        r = read_rows(R, a, b)
        got = solve_pose(R.sensors, r, prior)
        near = solve_pose(R.sensors, r, got[0] if got else prior, LANDMARKS, LM_GATE, LM_MAX_USE)
        if near and (got is None or math.hypot(near[0][0] - got[0][0], near[0][1] - got[0][1]) < LM_MAX_MOVE): got = near
        used = [i for i in range(len(r)) if 0 < r[i] < MAX_USE]
        if got is None or not used:
            out.append(f"// mark {g} at {R.t[a]:.1f} s: odom says field ({prior[0]:.1f}, {prior[1]:.1f}), the wall sensors had no usable reading there (nothing within {MAX_USE} in)")
            continue
        out.append(f"// mark {g} at {R.t[a]:.1f} s: odom says field ({prior[0]:.1f}, {prior[1]:.1f}), the walls say ({got[0][0]:.1f}, {got[0][1]:.1f}): odom off by "
                   f"{got[0][0] - prior[0]:+.1f}, {got[0][1] - prior[1]:+.1f} in ({', '.join(NAMES.get(round(R.sensors[i][2]) % 360, 'sensor') for i in used)} used)")
    return out


def mark_fixes(R, st, kps, max_in=10.0):
    """Where a deliberate DOWN mark was taken with a wall in sensor range, the walls say how far the odom had drifted there. Returns {key point: (dx, dy) in the FIELD frame to add}.
    12-21 run16: the third pickup was 6.3 in off in y and the third score 5.6 in off in x, with nothing on the field the claw could be snapped to."""
    fixes = {}
    for a, b in mark_groups(R)[1:]:
        prior = to_field(st, *R.pose(a, b))
        r = read_rows(R, a, b)
        got = solve_pose(R.sensors, r, prior)
        if got is None or not [i for i in range(len(r)) if 0 < r[i] < MAX_USE]:
            continue
        dx, dy = got[0][0] - prior[0], got[0][1] - prior[1]
        k = next((j for j, K in enumerate(kps) if K["a"] <= a <= K["b"]), None)
        if k and math.hypot(dx, dy) <= max_in and math.hypot(dx, dy) >= 1.0:
            fixes[k] = (dx, dy)
    return fixes


A_, B_, C_ = 23.62, 47.24, 68.7   # the EZPATH field grid: pins, stacks and goals sit on it
ITEMS = [(-A_, C_), (A_, C_), (-B_, B_), (B_, B_), (-C_, A_), (-A_, A_), (0, A_), (A_, A_), (C_, A_), (-A_, 0), (A_, 0), (-C_, -A_), (-A_, -A_), (0, -A_),
         (A_, -A_), (C_, -A_), (-B_, -B_), (B_, -B_), (-A_, -C_), (A_, -C_)]   # what the claw can pick up (pins and stacks)
CLAW_LOW = (0.0, 8.56)   # from the CAD: the intake's grip point is 8.56 in ahead of the DRIVETRAIN center (tip 9.56). If the odom point is not the drivetrain center, --claw 0 Y shifts it


def grip_rows(R):
    """The rows where the claw closed ON something: the bit goes up and stays up while it holds. A second one within 2 s is the same grab."""
    out = []
    for i in range(1, R.n):
        if R.grip[i] and not R.grip[i - 1] and (not out or R.t[i] - R.t[out[-1]] > 2):
            out.append(i)
    return out


def infer_start(R, prior, reach=None, span=12.0):
    """Where the robot started, from where it GRABBED things. Each grab puts the claw on a pin or stack, and those sit at known places on the field:
    so the start (x, y, heading) that puts every grab closest to a pin is the real one. Searches around the start you gave. The claw closing on a
    pin is only as exact as the pin is wide (a couple of inches), so this is a backup to the wall sensors. Returns (pose, note)."""
    reach = reach or CLAW_LOW
    ev = grip_rows(R)
    if len(ev) < 2:
        return None, f"only {len(ev)} grab(s) in the recording (needs 2 or more, and firmware that logs the grip): start not inferred"

    def claw_pts(st):
        pts = []
        for i in ev:
            fx, fy, fh = to_field(st, R.x[i], R.y[i], R.th[i])
            h = math.radians(fh)
            pts.append((fx + reach[0] * math.cos(h) + reach[1] * math.sin(h), fy - reach[0] * math.sin(h) + reach[1] * math.cos(h)))
        return pts

    def cost(st):
        return math.sqrt(sum(min((x - a) ** 2 + (y - b) ** 2 for a, b in ITEMS) for x, y in claw_pts(st)) / len(ev))

    best = (cost(prior), tuple(prior))
    for step, rng, hrng, hstep in ((1.0, span, 8, 2.0), (0.25, 1.5, 2, 0.5)):
        c = best[1]
        n, m = int(rng / step), int(hrng / hstep)
        for i in range(-n, n + 1):
            for j in range(-n, n + 1):
                for k in range(-m, m + 1):
                    st = (c[0] + i * step, c[1] + j * step, c[2] + k * hstep)
                    v = cost(st)
                    if v < best[0] - 1e-9: best = (v, st)
    rms0, rms1 = cost(prior), best[0]
    if rms1 > 2.5 or rms1 > rms0 - 0.3:
        return None, f"the {len(ev)} grabs land {rms0:.1f} in from the nearest pin with the start you gave; no better start was found (best {rms1:.1f} in): kept yours"
    p = best[1]
    return p, (f"start inferred from {len(ev)} grabs: ({p[0]:.1f}, {p[1]:.1f}) facing {p[2] % 360:.0f}, "
               f"moved {math.hypot(p[0] - prior[0], p[1] - prior[1]):.1f} in and {p[2] - prior[2]:+.0f} deg from yours; the grabs land {rms1:.1f} in from the pins (was {rms0:.1f})")


def to_base(p, st, st0):   # a pose in the frame of a run that started at field pose st, into the frame of the run that started at st0
    if st is None or st0 is None:
        return p
    fx, fy, fh = to_field(st, *p)
    x, y = from_field(st0, fx, fy)
    return (x, y, fh - st0[2])


def kp_pose(R, K):
    return R.pose(K["a"], K["b"]) if K["still"] else (R.x[K["a"]], R.y[K["a"]], R.th[K["a"]])


def merge_runs(R, kps, extra, max_gap=12, sts=None):
    """More readings of the same auton: each extra run is lined up key point by key point (same number of key points, same claw events) and the
    key point poses are averaged (the median when there are 3 or more runs), so one wobbly push does not decide where the robot goes.
    A run that does not line up, or is more than max_gap inches from the first anywhere, is skipped. Returns the poses and a summary line.
    sts: the field pose every run really started at (from the wall sensors, the first one is the base), so a run that was started a little off is
    put into the same frame first. None for a run = unknown, taken as started at the same place."""
    sts = sts or [None] * (len(extra) + 1)
    runs, skipped = [(R, kps, sts[0])], 0
    for j, (R2, k2) in enumerate(extra):
        same = len(k2) == len(kps) and all([e[1] for e in sorted(a["events"])] == [e[1] for e in sorted(b["events"])] for a, b in zip(kps, k2))
        if same and all(math.hypot(to_base(kp_pose(R2, b), sts[j + 1], sts[0])[0] - kp_pose(R, a)[0],
                                   to_base(kp_pose(R2, b), sts[j + 1], sts[0])[1] - kp_pose(R, a)[1]) <= max_gap for a, b in zip(kps, k2)):
            runs.append((R2, k2, sts[j + 1]))
        else:
            skipped += 1
    poses, worst = [], 0.0
    for k in range(len(kps)):
        ps = [to_base(kp_pose(r, ks[k]), s, sts[0]) for r, ks, s in runs]
        m = [sorted(p[i] for p in ps)[len(ps) // 2] if len(ps) > 2 else sum(p[i] for p in ps) / len(ps) for i in range(3)]
        poses.append(tuple(m))
        worst = max([worst] + [math.hypot(p[0] - m[0], p[1] - m[1]) for p in ps])
    s = f"{len(runs)} run(s) averaged" + (f", {skipped} skipped (different key points)" if skipped else "")
    return poses, s + (f", the runs disagree by up to {worst:.1f} in" if len(runs) > 1 else "")


def plan_snaps(R, kps, st, poses):
    """Every claw close should be a pin, every open a goal. Finds the element each one happened at, learns how far the claw reaches from the
    robot's own grabs (the median), and moves each pickup / score pose so the claw is exactly on the element. Things that don't match are kept as recorded."""
    found = {}
    for k, K in enumerate(kps):
        ev = sorted(e for e in K["events"] if e[1] in ("close", "open"))   # the claw events (not toggle flips)
        if not ev or k == 0:   # the first key point is the preload the robot starts with, not something on the field
            continue
        pose = poses[k]
        close = ev[0][1] == "close"
        pool = [(f"pin at ({p[0]:g}, {p[1]:g})", p) for p in PINS] if close else [(f"{n} at ({x:g}, {y:g})", (x, y)) for n, x, y in GOALS]
        c = sorted((math.hypot(f, s), f, name, p) for name, p in pool for f, s in [ahead(st, pose, p)]
                   if REACH_WINDOW[0] < f < REACH_WINDOW[1] and abs(s) < SIDE_WINDOW)
        found[k] = None if not c or (len(c) > 1 and c[1][0] < 1.5 * c[0][0]) else (close, c[0][2], c[0][3], c[0][1], pose)
    def med(v):
        return sorted(v)[len(v) // 2] if v else None
    reach = {b: med([v[3] for v in found.values() if v and v[0] == b]) for b in (True, False)}
    if MAP_MODE:
        reach = {True: CLAW_REACH, False: CLAW_REACH}
    shift_max = 9 if MAP_MODE else MAX_SHIFT   # map mode: a claw-off recording can be ~4 in short of where the claw would be
    snaps, notes, done = {}, {}, 0
    for k, v in found.items():
        what = "pickup" if any(e[1] == "close" for e in sorted(e for e in kps[k]["events"] if e[1] in ("close", "open"))[:1]) else "score"
        if v is None:
            notes[k] = f"{what}: no single field element found ahead of the claw, kept as recorded"
            continue
        close, name, p, _, pose = v
        h = math.radians(st[2] + pose[2])
        x, y = from_field(st, p[0] - reach[close] * math.sin(h), p[1] - reach[close] * math.cos(h))
        shift = math.hypot(x - pose[0], y - pose[1])
        if shift > shift_max:
            notes[k] = f"{what}: {name} is {shift:.1f} in from where it was recorded, kept as recorded"
            continue
        snaps[k], done = (x, y), done + 1
        notes[k] = f"{what}: {name}, claw reaches {reach[close]:.1f} in, moved {shift:.1f} in to line up"
    r = lambda b: "?" if reach[b] is None else f"{reach[b]:.1f}"
    return snaps, notes, f"snapped {done} of {len(found)} pickup/score points to the field layout (claw reach {r(True)} in at pins, {r(False)} in at goals)"


def split_cusps(R, d0, d1, min_len=3.0):
    """Rows d0..d1 cut into pieces that each drive one way. A recording that backs up and then drives forward is two drives (a stop in
    between), not one: giving both the same direction sent the robot the wrong way round. Returns [(a, b), ...]."""
    v = [(R.x[i + 1] - R.x[i]) * math.sin(math.radians(R.th[i])) + (R.y[i + 1] - R.y[i]) * math.cos(math.radians(R.th[i])) for i in range(d0, d1)]
    sm = [sum(v[max(0, j - 2):j + 3]) / len(v[max(0, j - 2):j + 3]) for j in range(len(v))]   # inches per row, + = forward
    cuts, sign, last = [d0], 0, 0
    for j, x in enumerate(sm):
        g = 1 if x > 0.15 else -1 if x < -0.15 else 0   # under about 3 in/s counts as not moving
        if g == 0:
            continue
        if sign and g != sign:
            c = d0 + (last + j) // 2 + 1
            if R.dist(cuts[-1], c) >= min_len and R.dist(c, d1) >= min_len:
                cuts.append(c)
        sign, last = g, j
    cuts.append(d1)
    return list(zip(cuts, cuts[1:]))


MAP_MODE = False   # --map: score and pickup poses come from the field CAD (goal / pin positions) and CLAW_REACH, not from where the recording stopped


JERRY = None   # the points drawn on path.jerryio.com: [(x, y), ...] robot-center positions in field inches, the first one is the start


def load_jerry(path):
    """A path.jerryio.com export (.txt): the end point of every segment is a place the robot center has to be. Returns ([(x, y)], start_heading)."""
    import json
    line = next(l for l in open(path, encoding="utf-8", errors="ignore") if l.startswith("#PATH.JERRYIO-DATA"))
    segs = json.loads(line.split(" ", 1)[1])["paths"][0]["segments"]
    c = [segs[0]["controls"][0]] + [sg["controls"][-1] for sg in segs]
    return [(p["x"], p["y"]) for p in c], c[0].get("heading", 0)


def warp_to_landmarks(R, kps, st, walls=None):
    """A recording is pushed by hand, so its odom drifts (the 12-21 recording had its first score 7 in off the goal and its pickup 10 in off the pin, while the replays, which
    drive smoothly, held the odom to 0.3 in). Every pickup (close) and score (open) is a landmark: the field has a pin or goal there, the claw reaches CLAW_REACH ahead of the
    robot center, so the robot center HAS to be at that element minus the reach along its heading. Each such key point is moved onto its element, key points in between get
    a shift blended from their neighbours, and the rows between are bent by the same amount (the same bending warp_to_jerry does). Headings are kept."""
    d = {0: (0.0, 0.0)}
    notes = []
    for k, K in enumerate(kps):
        if k == 0:
            continue
        kinds = [e[1] for e in sorted(K["events"]) if e[1] in ("close", "open")]
        if "--walls-only" in sys.argv:   # 12-22 run23: snapping to the CAD pins/goals moved the points 3-8 in off where it was recorded (the field is tilted, the CAD is not): keep the recording, fix only what the walls measured
            kinds = []
        if not kinds:
            if walls and k in walls:   # nothing to snap to, but the walls measured the drift here
                x, y, t = kp_pose(R, K)
                f = to_field(st, x, y, t)
                tx, ty = from_field(st, f[0] + walls[k][0], f[1] + walls[k][1])
                d[k] = (tx - x, ty - y)
                notes.append(f"kp{k}: walls, moved {math.hypot(*d[k]):.1f} in")
            continue
        x, y, t = kp_pose(R, K)
        f = to_field(st, x, y, t)
        h = math.radians(f[2])
        tip = (f[0] + CLAW_REACH * math.sin(h), f[1] + CLAW_REACH * math.cos(h))
        pool = [(p[0], p[1], f"pin at ({p[0]:g}, {p[1]:g})") for p in PINS] if kinds[-1] == "close" else [(gx, gy, n) for n, gx, gy in GOALS]
        dist, ex, ey, name = min((math.hypot(ex - tip[0], ey - tip[1]), ex, ey, n) for ex, ey, n in pool)
        second = sorted(math.hypot(ex - tip[0], ey - tip[1]) for ex, ey, n in pool)[1]
        if 14 < dist <= 18 and second > 1.8 * dist and kinds[-1] == "close":   # a hand-pushed recording can drift 15 in by its third pickup (12-21 run17); one pin that much nearer than all the others is the one it grabbed
            dist = 0
        if dist > 14:
            if walls and k in walls:
                tx, ty = from_field(st, f[0] + walls[k][0], f[1] + walls[k][1])
                d[k] = (tx - x, ty - y)
                notes.append(f"kp{k}: no pin/goal within 14 in of the claw tip ({name}, {dist:.0f} in): the walls measured the drift, moved {math.hypot(*d[k]):.1f} in")
            else:
                notes.append(f"kp{k}: no pin/goal within 14 in of the claw tip ({name}, {dist:.0f} in), left as recorded")
            continue
        reach = CLAW_REACH - (PICKUP_DEEPER if kinds[-1] == "close" else SCORE_DEEPER)   # a pickup goes in further than the grip point: the pin has to be inside the claw
        cx, cy = ex - reach * math.sin(h), ey - reach * math.cos(h)
        tx, ty = from_field(st, cx, cy)
        d[k] = (tx - x, ty - y)
        notes.append(f"kp{k}: {name}, moved {math.hypot(*d[k]):.1f} in")
    if len(d) < 2:
        return "no landmarks"
    ks = sorted(d)
    for k in range(len(kps)):   # key points without a landmark: blended between the landmarks around them, in key point order
        if k in d:
            continue
        lo = max((j for j in ks if j < k), default=0)
        hi = min((j for j in ks if j > k), default=None)
        d[k] = d[lo] if hi is None else tuple(d[lo][i] + (k - lo) / (hi - lo) * (d[hi][i] - d[lo][i]) for i in (0, 1))
    for i in range(R.n):
        k = next((j for j in range(len(kps)) if i <= kps[j]["b"]), len(kps) - 1)
        if i >= kps[k]["a"] or k == 0:
            f = d[k]
        else:
            b0 = kps[k - 1]["b"]
            w = (i - b0) / max(1, kps[k]["a"] - b0)
            f = (d[k - 1][0] + w * (d[k][0] - d[k - 1][0]), d[k - 1][1] + w * (d[k][1] - d[k - 1][1]))
        R.x[i] += f[0]
        R.y[i] += f[1]
    return "landmarks: " + "; ".join(notes)


def warp_to_jerry(R, kps, st):
    """The drawn path is the truth for where the robot center goes on the field (the recording only knows where the odom thought it was). Every key
    point after the start is moved onto its drawn point, and the rows between are bent by the same amount, so the path stays smooth. Headings are kept."""
    if len(JERRY) != len(kps):
        print(f"// WARNING: the jerry path has {len(JERRY)} points but the recording has {len(kps)} key points: not lined up, the recording is used as is")
        return
    d = [(0.0, 0.0)]
    for k in range(1, len(kps)):
        cx, cy = kp_pose(R, kps[k])[:2]
        tx, ty = from_field(st, *JERRY[k])
        d.append((tx - cx, ty - cy))
    for i in range(R.n):
        k = next((j for j in range(len(kps)) if i <= kps[j]["b"]), len(kps) - 1)
        if i >= kps[k]["a"] or k == 0:
            f = d[k]
        else:   # between two key points: blends from the last one's shift to the next one's
            b0 = kps[k - 1]["b"]
            w = (i - b0) / max(1, kps[k]["a"] - b0)
            f = (d[k - 1][0] + w * (d[k][0] - d[k - 1][0]), d[k - 1][1] + w * (d[k][1] - d[k - 1][1]))
        R.x[i] += f[0]
        R.y[i] += f[1]
    print("// warped onto the jerry path: " + ", ".join(f"kp{k} {math.hypot(*d[k]):.1f} in" for k in range(1, len(d))))


# ---- EZ-Template 4.0.0-beta.7's own path code, ported (drive/purepursuit_math.cpp, set_pid/set_odom_pid.cpp): the robot does NOT drive through your waypoints
EZ_SPACING, EZ_LOOK, EZ_W_SMOOTH, EZ_W_DATA, EZ_TOL = 0.5, 16.0, 0.75, 0.03, 1e-4   # library defaults, and src/autons.cpp (look ahead 16 in)


def ez_path(cur, wps):
    """cur = (x, y); wps = [(x, y, theta or None, 'fwd'|'rev')]. Returns the injected + smoothed path the robot chases, as [(x, y)]."""
    inp = [[cur[0], cur[1], None, wps[0][3]]] + [list(w) for w in wps]
    i = 0
    while i < len(inp) - 1:   # a waypoint with a heading gets a point EZ_LOOK ahead of it along that heading (boomerang)
        if inp[i][2] is not None:
            d = -1 if inp[i][3] == "rev" else 1
            a = math.radians(inp[i][2])
            inp.insert(i + 1, [inp[i][0] + EZ_LOOK * d * math.sin(a), inp[i][1] + EZ_LOOK * d * math.cos(a), None, inp[i][3]])
        i += 1
    out, allow = [], False
    for i in range(len(inp) - 1):
        n = int(math.hypot(inp[i + 1][0] - inp[i][0], inp[i + 1][1] - inp[i][1]) / EZ_SPACING)
        out.append(list(inp[i]))
        for j in range(n):
            if inp[i + 1][2] is None:
                ang = math.atan2(inp[i + 1][0] - inp[i][0], inp[i + 1][1] - inp[i][1])
                q = [inp[i][0] + EZ_SPACING * (j + 1) * math.sin(ang), inp[i][1] + EZ_SPACING * (j + 1) * math.cos(ang)]
                if math.hypot(q[0] - inp[0][0], q[1] - inp[0][1]) >= EZ_LOOK:
                    allow = True
                if math.hypot(q[0] - inp[i + 1][0], q[1] - inp[i + 1][1]) >= EZ_SPACING and allow:
                    out.append([q[0], q[1], None, inp[i + 1][3]])
            else:
                break
    out.append(list(inp[-1]))
    # smoothing (path_dont_touch_mask + smooth_path)
    dont, allow, after, t = [], False, False, 0
    for i, pt in enumerate(out):
        d = False
        if math.hypot(pt[0] - out[0][0], pt[1] - out[0][1]) > EZ_LOOK and not allow:
            allow = True
        if after:
            t += 1
            d = True
            if t > EZ_LOOK / EZ_SPACING:
                t, after = 0, False
        if pt[2] is not None or not allow or i == 1:
            d = True
        if i + 1 < len(out) and out[i][3] != out[i + 1][3]:
            d = True
        dont.append(d)
        if pt[2] is not None:
            after = True
            t += 1
    new = [[q[0], q[1]] for q in out]
    if len(out) >= 3:
        change, passes = EZ_TOL, 0
        while change >= EZ_TOL and passes < 5000:
            passes += 1
            change = 0.0
            for i in range(1, len(out) - 2):
                if not dont[i]:
                    for k in range(2):
                        yi = new[i][k]
                        y2 = yi + EZ_W_DATA * (out[i][k] - yi) + EZ_W_SMOOTH * (new[i + 1][k] + new[i - 1][k] - 2 * yi)
                        new[i][k] = y2
                        change += abs(y2 - yi)
    path = [(q[0], q[1]) for q in new]
    last_theta = wps[-1][2]
    if last_theta is not None:   # the path ends at the waypoint, not at the point past it
        k = max(range(len(path)), key=lambda i: -math.hypot(path[i][0] - wps[-1][0], path[i][1] - wps[-1][1]))
        path = path[:k + 1]
    return path


def follow(path, step=0.25):
    """An ideal pure pursuit: it always heads for the point EZ_LOOK ahead on the path (steering is instant). Returns the drive as [(x, y)]."""
    pos, k, trace = path[0], 0, [path[0]]
    arc = [0.0]
    for a, b in zip(path, path[1:]):
        arc.append(arc[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    for _ in range(4000):
        if math.hypot(pos[0] - path[-1][0], pos[1] - path[-1][1]) < 0.15:
            break
        while k + 1 < len(path) and math.hypot(path[k + 1][0] - pos[0], path[k + 1][1] - pos[1]) <= math.hypot(path[k][0] - pos[0], path[k][1] - pos[1]):
            k += 1
        want = min(arc[k] + EZ_LOOK, arc[-1])
        j = next((i for i in range(k, len(path)) if arc[i] >= want), len(path) - 1)
        tx, ty = path[j]
        d = math.hypot(tx - pos[0], ty - pos[1]) or 1e-9
        pos = (pos[0] + step * (tx - pos[0]) / d, pos[1] + step * (ty - pos[1]) / d)
        trace.append(pos)
    trace.append(path[-1])
    return trace


def refine_waypoints(p0, wps, ref, direction="fwd", iters=14):
    """wps = [(x, y, heading or None, speed)] for one drive, ref = the recorded path [(x, y)]. The robot does not drive through its waypoints (EZ-Template smooths the
    path and chases a point EZ_LOOK ahead on it), so every waypoint but the last is moved by how far the simulated drive is from the recording there, until they match.
    Returns the moved waypoints."""
    if len(wps) < 2 or len(ref) < 2:
        return wps
    cur = [list(w) for w in wps]
    def trace_of(c):
        return follow(ez_path(p0, [(w[0], w[1], w[2], direction) for w in c]))
    def nearest_on(poly, q):
        best = (1e9, q)
        for a, b in zip(poly, poly[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy
            t = 0 if L2 == 0 else max(0, min(1, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / L2))
            pt = (a[0] + t * dx, a[1] + t * dy)
            d = math.hypot(q[0] - pt[0], q[1] - pt[1])
            if d < best[0]:
                best = (d, pt)
        return best[1]
    def worst(c):
        tr = trace_of(c)
        return max(math.hypot(q[0] - nearest_on(tr, q)[0], q[1] - nearest_on(tr, q)[1]) for q in ref[::3] + [ref[-1]])
    best, best_w = [list(w) for w in cur], worst(cur)
    for _ in range(iters):
        tr = trace_of(cur)
        for k in range(len(cur) - 1):
            w = (cur[k][0], cur[k][1])
            on_trace = nearest_on(tr, w)    # where the robot really passes by this waypoint
            want = nearest_on(ref, on_trace)  # where you were there
            cur[k][0] += 0.8 * (want[0] - on_trace[0])
            cur[k][1] += 0.8 * (want[1] - on_trace[1])
        w_now = worst(cur)
        if w_now < best_w:
            best, best_w = [list(w) for w in cur], w_now
    return [tuple(w) for w in best]


# The goals from the field CAD (Field Assembly.step) and the robot's footprint from the robot CAD (robot (4).step, 2026-12-19), both with heights. A robot cannot be inside a goal: the
# 12-19 replays of the 4th auton stopped 2.2 and 3.3 in short at the two goals and sat there 0.75 s. The robot's front is not a box: at floor level (below 3.25 in) the frame corners reach
# 7.5 in ahead but the middle 6 in is a recess only 4.0 in from the center (a 5.61 in goal fits in it); above 3.25 in the claw area reaches 8.85 in.
GOALS_CAD = [(23.32, 46.64, 3.25), (-23.32, -46.64, 3.25), (-46.64, -23.32, 3.25), (46.64, 23.32, 3.25),   # alliance goals
             (23.32, -46.64, 9.12), (-46.64, 23.32, 9.12), (46.64, -23.32, 9.12), (-23.32, 46.64, 9.12), (0.0, 0.0, 12.12)]   # neutral goal stacks, center goal
GOAL_HALF = 2.8
FOOT = [(0.0, 3.25, -7.31, -3.0, -7.54, 7.51), (0.0, 3.25, 3.0, 7.31, -7.54, 7.51), (0.0, 3.25, -3.0, 3.0, -7.54, 4.0),   # (z0, z1, x0, x1, y_back, y_front) in the robot frame, x right, y forward
        (3.25, 20.0, -8.1, 8.1, -8.05, 7.5), (3.25, 20.0, -3.0, 3.0, -8.05, 8.7)]
MERGE_IN, MERGE_DEV, MERGE_TURN = 14, 4, 30         # a short reposition (a turn in place and a hop) between two stops is flown as one drive


def goal_overlap(st, pose, extra=()):
    """How far (in) the robot's footprint at this odom pose is inside a goal (0 = clear), by its height: separating-axis test of each footprint block against each goal square."""
    f = to_field(st, *pose)
    h = math.radians(f[2])
    fx, fy, rx, ry = math.sin(h), math.cos(h), math.cos(h), -math.sin(h)
    worst = 0.0
    for z0, z1, x0, x1, yb, yf in FOOT:
        A = [(f[0] + a * rx + b * fx, f[1] + a * ry + b * fy) for a, b in ((x0, yb), (x1, yb), (x1, yf), (x0, yf))]
        for ob in (*GOALS_CAD, *extra):
            gx, gy, gh = ob[:3]
            hf = ob[3] if len(ob) > 3 else GOAL_HALF
            if z0 >= gh:
                continue   # this part of the robot is above the goal
            B = [(gx - hf, gy - hf), (gx + hf, gy - hf), (gx + hf, gy + hf), (gx - hf, gy + hf)]
            best = 1e9
            for poly in (A, B):
                for i in range(4):
                    (x1_, y1_), (x2_, y2_) = poly[i], poly[(i + 1) % 4]
                    nx, ny = y1_ - y2_, x2_ - x1_
                    n = math.hypot(nx, ny)
                    nx, ny = nx / n, ny / n
                    pa = [q[0] * nx + q[1] * ny for q in A]
                    pb = [q[0] * nx + q[1] * ny for q in B]
                    best = min(best, min(max(pa), max(pb)) - max(min(pa), min(pb)))
            if best > 0:
                worst = max(worst, best)
    return worst


def sweep_overlap(st, a, b, heading, frac=1.0, extra=()):
    """The most the robot footprint is inside a goal while driving a to b facing `heading` (the last `1 - frac` of the drive is not checked)."""
    return max(goal_overlap(st, (a[0] + (b[0] - a[0]) * t / 16 * frac, a[1] + (b[1] - a[1]) * t / 16 * frac, heading), extra) for t in range(17))


def shortcut(st, pts, rev, end_in_goal):
    """Speed: the hand-driven recording wiggles (it swings out to line up, goes round things). The robot takes the straightest line between the points that its outline (CAD) can drive without
    touching a goal or a single stack, and turns to the exact heading at the stops. Pins near the end of the drive are the thing it is going to, so they don't count there."""
    f_end = to_field(st, pts[-1][0], pts[-1][1], 0)
    f_beg = to_field(st, pts[0][0], pts[0][1], 0)   # a pin next to where the drive starts is the one it just picked up (or is leaving): not an obstacle
    extra = [(px, py, 9.0, 2.0) for px, py in PINS if math.hypot(px - f_end[0], py - f_end[1]) > 14 and math.hypot(px - f_beg[0], py - f_beg[1]) > 14]
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1:
            a, b = pts[i], pts[j]
            if math.hypot(b[0] - a[0], b[1] - a[1]) >= 4 and sweep_overlap(st, a, b, bearing(a, b) + (180 if rev else 0), 0.6 if end_in_goal and j == len(pts) - 1 else 1.0, extra) <= 0.3:
                break
            j -= 1
        out.append(pts[j])
        i = j
    return out


def clear_pts(st, pts, rev, end_in_goal):
    """Drive points the robot can really take: a leg whose swept footprint (CAD outline) clips a goal gets one detour point, the smallest sideways push that clears it.
    The recording was driven by hand and often clipped a goal (it gets pushed); the robot gets pinned on it instead (the 12-21 replay stopped 16 in short)."""
    out = [pts[0]]
    for i in range(1, len(pts)):
        a, b = out[-1], pts[i]
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        frac = 0.6 if end_in_goal and i == len(pts) - 1 else 1.0   # a scoring stop is meant to end at the goal
        h = lambda p, q: bearing(p, q) + (180 if rev else 0)
        if L < 4 or sweep_overlap(st, a, b, h(a, b), frac) <= 0.3:
            out.append(b)
            continue
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        best = None
        for d in range(2, 15):
            for sg in (1, -1):
                q = ((a[0] + b[0]) / 2 - sg * d * uy, (a[1] + b[1]) / 2 + sg * d * ux)
                f = to_field(st, q[0], q[1], 0)
                if abs(f[0]) > 62 or abs(f[1]) > 62:
                    continue
                if max(sweep_overlap(st, a, q, h(a, q)), sweep_overlap(st, q, b, h(q, b), frac)) <= 0.3:
                    best = q
                    break
            if best:
                break
        if best:
            out.append(best)
        out.append(b)
    return out


def dogleg_skips(kps, poses):
    """Key points to fly through instead of stopping at: a still point with no claw/lift/toggle action, reached by a short hop after a turn in place, that lies between the stops
    around it (not past either). 'turns first, then goes directly to the goal point' instead of turn, short drive, turn, drive."""
    skip = set()
    for k in range(1, len(kps) - 1):
        if kps[k]["events"] or not kps[k]["still"]:
            continue
        j = k - 1
        while j in skip and j > 0:   # a run of hops: the stop before them is the one the drive really starts from
            j -= 1
        p0, p1, p2 = poses[j], poses[k], poses[k + 1]
        if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 4 and k + 1 < len(kps) and not any(e[1] == "open" for e in kps[k + 1]["events"]):   # a hop of a few inches between two stops is not worth a stop of its own
            skip.add(k)
            continue
        vx, vy = p2[0] - p0[0], p2[1] - p0[1]
        L = math.hypot(vx, vy)
        if L < 4:
            continue
        t = ((p1[0] - p0[0]) * vx + (p1[1] - p0[1]) * vy) / (L * L)
        dev = abs((p1[0] - p0[0]) * vy - (p1[1] - p0[1]) * vx) / L
        if 0.1 < t < 0.9 and dev < MERGE_DEV and math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < MERGE_IN and abs(wrap(p1[2] - p0[2])) > MERGE_TURN:
            skip.add(k)
        elif (0.1 < t < 0.99 and dev < MERGE_DEV * 2 and any(e[1] == "close" for e in kps[k + 1]["events"])
              and math.hypot(p2[0] - p1[0], p2[1] - p1[1]) < SLOW_DIST + 6):   # a pause just short of a pickup: the approach is one smooth move (it creeps through the last inches anyway)
            skip.add(k)
    return skip


def convert(R, name, max_speed=110, start=None, extra=(), targets=None, tight=True):
    """targets: a dict that gets filled with where every key point was sent (for compare()). tight: the code asks for tighter stops (0.5 in)."""
    kps = keypoints(R)
    for i, w in enumerate(sys.argv[:-1]):   # --noevent N: the claw event at key point N was a stray (closed early, away from any pin): the stop is just a stop
        if w == "--noevent" and sys.argv[i + 1].isdigit() and int(sys.argv[i + 1]) < len(kps) and int(sys.argv[i + 1]) > 0:
            kps[int(sys.argv[i + 1])]["events"] = []
    for flag, kind in (("--pickup", "close"), ("--score", "open")):   # you say which key points are pickups / scores (when the claw events can't tell: it was closed early, or there is no claw)
        for i, w in enumerate(sys.argv):
            if w == flag and i + 1 < len(sys.argv) and sys.argv[i + 1].isdigit() and int(sys.argv[i + 1]) < len(kps):
                K = kps[int(sys.argv[i + 1])]
                if not any(e[1] == kind for e in K["events"]):
                    K["events"].append((K["a"], kind))
    for a, b in mark_groups(R):   # DOWN while recording at a stop = "this is a score": the stop becomes a drop (an open) even if the claw isn't on the robot to record one
        if R.dist(a, 0) <= 1.5:
            continue   # the start reading the Brain takes by itself (the robot has not moved yet)
        cands = [(math.hypot(R.x[a] - kp_pose(R, K)[0], R.y[a] - kp_pose(R, K)[1]), k) for k, K in enumerate(kps) if k > 0 and K["still"]]
        flagged = {int(sys.argv[i + 1]) for i, w in enumerate(sys.argv[:-1]) if w == "--pickup" and sys.argv[i + 1].isdigit()}   # a DOWN mark at a stop you named a pickup is the pickup mark, not a score
        if cands and min(cands)[1] in flagged:
            continue
        if cands and min(cands)[0] < 3 and not any(e[1] == "open" for e in kps[min(cands)[1]]["events"]):
            kps[min(cands)[1]]["events"].append((a, "open"))
    if JERRY and start:
        extra = ()   # the drawn path decides the positions, so one reading is enough
        warp_to_jerry(R, kps, start)
    note_start, sts = "", None
    if start:   # the real start of each run, from the wall sensors (the one you gave is only the first guess)
        found = [true_start(r, start) for r in [R, *extra]]
        note_start = found[0][1]
        if found[0][0] is not None:
            start = found[0][0]
            sts = [p for p, _ in found]   # a run with no measured start is taken as started where the first one did
        elif "--infer-start" in sys.argv:   # no wall sensors: the grabs against the pins and stacks
            guess, note = infer_start(R, start)
            note_start += "; " + note
            if guess: start = guess
    marks = mark_report(R, start) if start and R.sensors and mark_groups(R) else []
    if start and not extra and "--no-landmarks" not in sys.argv:   # on by default: pickups/scores are moved onto the CAD pins/goals
        marks.append("// " + warp_to_landmarks(R, kps, start, mark_fixes(R, start, kps) if R.sensors and mark_groups(R) else None))
    poses, runs_note = merge_runs(R, kps, [(R2, keypoints(R2)) for R2 in extra], sts=sts)
    snaps, notes, summary = plan_snaps(R, kps, start, poses) if start and ("--snap" in sys.argv or MAP_MODE) else ({}, {}, "nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)")
    summary = f"{runs_note}; {summary}" + "".join("\n" + m for m in marks)
    if start:
        summary += f"\n// {note_start}\n// register it in auton_options (main.cpp):  {{\"{name}\", {name}, toggles::BLUE, {{{start[0]:.1f}, {start[1]:.1f}, {start[2]:.1f}}}}},   // the wall sensors line the robot up with this"
        out = ["  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them"]
    else:
        out = ["  chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // starting pose"]
    if tight:
        out.append("  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in")
    if targets is not None:
        targets.update(start=start, pts=[], R=R)
    skip = dogleg_skips(kps, poses) if "--no-merge" not in sys.argv else set()
    direct = {k + 1 for k in skip}
    commanded = R.lift[0]   # the last lift height the code asked for
    pending = None          # a lift raise that rides along with the next drive
    prev, post_h = None, None
    real_xy = (poses[0][0], poses[0][1])

    for k, K in enumerate(kps):
        if k in skip:
            out.append(f"// key point {k} ({poses[k][0]:.1f}, {poses[k][1]:.1f}) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there")
            continue
        pose = poses[k]
        if k in snaps:
            pose = (snaps[k][0], snaps[k][1], pose[2])
        if targets is not None:
            targets["pts"].append({"k": k, "pose": pose, "still": K["still"], "events": sorted(K["events"]), "t": R.t[K["a"]]})
        if k in notes:
            out.append("// " + notes[k])
        blocked_prev = bool(start) and prev is not None and goal_overlap(start, prev_pose) > 0.5
        if start and 0 < k and goal_overlap(start, pose) > 0.5:
            out.append(f"// key point {k}: the robot's footprint is {goal_overlap(start, pose):.1f} in inside a goal here (field CAD): it will touch the goal and stop short of this point")
        close_ev =[e for e in K["events"] if e[1] == "close"]
        pickup, score = bool(close_ev), any(e[1] == "open" for e in K["events"])
        # a stop just before a pickup (12-21: the recording paused 3.6 in short of it, the fast leg ended with the claw tip touching the pin) is part of the slow approach too
        near_pickup = k + 1 < len(kps) and any(e[1] == "close" for e in kps[k + 1]["events"]) and math.hypot(poses[k + 1][0] - pose[0], poses[k + 1][1] - pose[1]) < SLOW_DIST + 4
        slowz = pickup or (near_pickup and not score)
        first_move, mid, post_turn, drive_cmd, start_turn_cmd, length = [], [], [], None, None, 0
        turned_h, post_h = post_h, None   # the heading the last move really left it with when that was a turn in place at the end (not the stop's recorded one)
        wait = "chassis.pid_wait();" if K["still"] or K["events"] and any(e[1] == "close" for e in K["events"]) else "chassis.pid_wait_quick_chain();"

        if prev is not None:
            m0, m1 = prev["b"], K["a"]
            s = next((i for i in range(m0, m1 + 1) if R.dist(i, m0) > 1.5), None)
            if s is None:   # it never went anywhere: at most a turn in place
                if abs(wrap(pose[2] - prev_pose[2])) > 8:   # the heading it ends this stop with (the next drive starts from it), not the one it had when the stop began: a slow turn in place keeps counting as still
                    start_turn_cmd = (pose[2], None, False)
                d0 = d1 = None
            else:
                start_turn = abs(R.th[s] - R.th[m0]) > TURN_MIN
                d0 = s if start_turn else m0
                e = next((i for i in range(m1, m0 - 1, -1) if R.dist(i, m1) > 1.5), m0)
                end_turn = e > d0 and abs(R.th[m1] - R.th[e]) > TURN_MIN
                d1 = e if end_turn else m1
                if d1 <= d0 or R.dist(d0, d1) < 2:
                    d0 = d1 = None
                    if start_turn:
                        start_turn_cmd = (pose[2], None, False)   # the heading the stop ends with: R.th[s] is where a slow turn in place happened to be when the position first moved (69 deg here, it ends at 174)
            drive_rev = False
            if d0 is not None:
                subs = [(d0, d1)] if k in direct else split_cusps(R, d0, d1)
                cmds, length = [], 0.0
                cur_h = R.th[s] if start_turn else (turned_h if turned_h is not None else prev_pose[2])   # the way the robot faces when this drive starts
                for si, (a0, a1) in enumerate(subs):
                    last = si == len(subs) - 1
                    p0 = (real_xy[0], real_xy[1]) if si == 0 else (R.x[a0], R.y[a0])   # where the robot really is: the last point it was sent to (a recorded 3 in hop after a pickup is not driven, 12-21 run14 started the last leg 3 in sideways)
                    p1 = (pose[0], pose[1]) if last else (R.x[a1], R.y[a1])
                    pts = [p0, p1] if k in direct else rdp([p0] + [(R.x[i], R.y[i]) for i in range(a0 + 1, a1)] + [p1], RDP_EPS)
                    dot = sum((R.x[i + 1] - R.x[i]) * math.sin(math.radians(R.th[i])) + (R.y[i + 1] - R.y[i]) * math.cos(math.radians(R.th[i]))
                              for i in range(a0, a1))
                    rev = dot < 0
                    drive_rev = rev
                    if start and "--no-clear" not in sys.argv:
                        into = last and (pickup or score)   # a pickup/score ends on its target: the last stretch is allowed to touch it (the straight-in handles the heading)
                        npts = clear_pts(start, pts if "--no-shortcut" in sys.argv else shortcut(start, pts, rev, into), rev, into)
                        if len(npts) != len(pts):
                            out.append(f"// key point {k}: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it")
                        pts = npts
                    lead_used = None
                    if start and last and (pickup or score) and not rev and "--no-lead" not in sys.argv:
                        # a pickup/score faces its pin/goal, so the last leg comes in ON that line: the 12-21 replay swung in from the side, ended 17 deg off (the pure-pursuit path never got
                        # to the end heading) and clipped the goal with its corner. A lead-in point LEAD in back along the heading makes the approach straight.
                        hh = math.radians(pose[2])
                        for lead_len in (l for l in (LEAD_IN, 8, 6, 4) if l <= math.hypot(p1[0] - p0[0], p1[1] - p0[1]) - 2):   # not behind where the leg starts
                            lead = (p1[0] - lead_len * math.sin(hh), p1[1] - lead_len * math.cos(hh))
                            if goal_overlap(start, (lead[0], lead[1], pose[2])) <= 0.3:
                                keep = [q for q in pts[:-1] if math.hypot(q[0] - p1[0], q[1] - p1[1]) > lead_len + 2]
                                pts = (keep if keep else [pts[0]]) + [lead, p1]
                                lead_used = lead_len
                                run_in, aligned = 0.0, len(pts) >= 3   # every piece of the path in the last LOOK_IN inches (the robot's look-ahead) must already run along the heading: a corner closer than that gets cut
                                for qa, qb in zip(reversed(pts[:-2]), reversed(pts[1:-1])):
                                    if run_in >= 16:
                                        break
                                    aligned = aligned and abs(wrap(bearing(qa, qb) - pose[2])) < 8
                                    run_in += math.hypot(qb[0] - qa[0], qb[1] - qa[1])
                                if aligned:
                                    lead_used = None   # it is already coming in along the line: no need to stop and turn, one smooth move (it still creeps at the end)
                                break
                    if "--debug-pts" in sys.argv: print(f"//DBG kp{k} pts {[(round(a,1), round(b,1)) for a, b in pts]}")
                    aim = next((q for q in pts[1:] if math.hypot(q[0] - pts[0][0], q[1] - pts[0][1]) >= 5), pts[-1])   # the way it has to head to start
                    go = bearing(pts[0], aim) + (180 if rev else 0)
                    if "--debug-pts" in sys.argv: print(f"//DBG2 kp{k} go={go:.0f} cur_h={cur_h:.0f} start_turn={start_turn} prev_h={prev_pose[2]:.0f} si={si}")
                    if si == 0 and start_turn:   # it turns to face where it is going, not to the heading the hand-driven recording happened to have (a robot can't slide sideways)
                        start_turn_cmd = (go, pts[1], rev)
                    if (si > 0 or not start_turn) and abs(wrap(go - cur_h)) > TURN_FIX:
                        cmds += [f"chassis.pid_turn_set({num(wrap(go), 1)}_deg, {TURN_SPEED});   // it starts this drive {abs(wrap(go - cur_h)):.0f} deg off its heading: turns first", TURN_WAIT]
                    if lead_used:
                        # 12-21 run: a path with a corner at the end is cut by the robot's pure pursuit (it arrived 17-50 deg off and clipped the goal, and the next move started from the wrong place).
                        # So: drive straight to the lead point, turn to the exact heading (turn PID, it can't be cut), then drive straight in by the lead distance (heading held by the IMU).
                        ptsA = pts[:-1]
                        lead = pts[-2]
                        if len(ptsA) >= 2 and math.hypot(lead[0] - ptsA[0][0], lead[1] - ptsA[0][1]) >= 1.5:
                            segA = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(ptsA, ptsA[1:]))
                            fa = min(max_speed, 110 if segA > 30 else 100 if segA > 18 else 90 if segA > 10 else 80)
                            wA = [f"{{{{{num(q[0])}_in, {num(q[1])}_in}}, ez::fwd, {fa}}}" for q in ptsA[1:]]
                            cmds.append(("chassis.pid_odom_set({" + (",\n" + " " * 24).join(wA) + "}, true);") if len(wA) > 1 else f"chassis.pid_odom_set({wA[0]}, true);")
                            cmds.append("chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point")
                            hA = bearing(ptsA[-2], ptsA[-1])
                        else:
                            hA = cur_h
                        # faces the target point from where it really stopped (12-21 run13: the lead stop was 1.2 in to the side, a fixed heading then left that offset to the end, and the corner caught the goal 2.7 in short)
                        cmds += [f"chassis.pid_turn_set({{{num(p1[0])}_in, {num(p1[1])}_in}}, ez::fwd, {TURN_SPEED});   // faces the pin/goal from wherever it stopped", TURN_WAIT]
                        p0, pts = lead, [lead, p1]
                        cur_h = wrap(pose[2])
                    # the end: a heading that differs from the travel direction is a boomerang end. a pickup or score must face its target, so the bar is lower
                    back = next((p for p in reversed(pts[:-1]) if math.hypot(pts[-1][0] - p[0], pts[-1][1] - p[1]) >= 5), pts[0])
                    facing = bearing(back, pts[-1]) + (180 if rev else 0)
                    with_heading = last and not end_turn and not rev and abs(wrap(pose[2] - facing)) > (4 if pickup or score else HEADING_MIN)
                    seg_len = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
                    length += seg_len
                    cur_h = wrap(pose[2]) if with_heading else facing
                    fast = min(max_speed, 110 if seg_len > 30 else 100 if seg_len > 18 else 90 if seg_len > 10 else 80)
                    end_speed = (SLOW_SPEED if slowz else min(fast, SCORE_SPEED) if score else fast) if last else fast
                    wps, cum = [], 0.0
                    for i in range(1, len(pts)):
                        seg = math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
                        if last and slowz and seg_len > SLOW_DIST + 4 and cum < seg_len - SLOW_DIST < cum + seg:   # the point where it starts to slow
                            f = (seg_len - SLOW_DIST - cum) / seg
                            wps.append((pts[i - 1][0] + f * (pts[i][0] - pts[i - 1][0]), pts[i - 1][1] + f * (pts[i][1] - pts[i - 1][1]), None, fast))
                        cum += seg
                        slow_part = last and slowz and cum > seg_len - SLOW_DIST + 1e-9 and i < len(pts) - 1
                        wps.append((pts[i][0], pts[i][1], None, SLOW_SPEED if slow_part else fast))
                    wps[-1] = (p1[0], p1[1], wrap(pose[2]) if with_heading else None, end_speed)
                    wps = [w for i, w in enumerate(wps) if i == 0 or (round(w[0], 2), round(w[1], 2)) != (round(wps[i - 1][0], 2), round(wps[i - 1][1], 2))]   # no point twice in a row
                    if len(wps) >= 2 and "--refine" in sys.argv:   # the robot smooths the path and cuts corners: move the waypoints so the real path is the one you pushed
                        wps = refine_waypoints(p0, wps, [(R.x[i], R.y[i]) for i in range(a0, a1 + 1)] + [p1], "rev" if rev else "fwd")
                    dr = "ez::rev" if rev else "ez::fwd"

                    def wp(w):
                        h = f", {num(w[2], 1)}_deg" if w[2] is not None else ""
                        return f"{{{{{num(w[0])}_in, {num(w[1])}_in{h}}}, {dr}, {w[3]}}}"
                    if lead_used:
                        cmds.append(f"chassis.pid_odom_set({{{{{num(p1[0])}_in, {num(p1[1])}_in}}, ez::fwd, {end_speed}}}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)")
                    elif "--relative-backout" in sys.argv and len(wps) == 1 and rev and last and wps[0][2] is None and blocked_prev and seg_len >= 3:   # off by default: the wheel-encoder drive does not track distance on this robot (12-21 logs), odom moves do
                        ux, uy = (p1[0] - p0[0]) / (seg_len or 1), (p1[1] - p0[1]) / (seg_len or 1)   # the way it travels: backing further along it clears the goal
                        hs = [pose[2]] + ([poses[k + 1][2]] if k + 1 < len(poses) else [])
                        extra_back = 0.0
                        while extra_back < 8 and max(goal_overlap(start, (p1[0] + ux * extra_back, p1[1] + uy * extra_back, h)) for h in hs) > 0.3:
                            extra_back += 0.5
                        more = f", +{extra_back:.1f} in so it can turn clear of the goal" if extra_back else ""
                        cmds.append(f"chassis.pid_drive_set(-{num(seg_len + extra_back)}_in, {end_speed});   // backs out by what you pushed{more}, from wherever it really stopped (it was against a goal), not to a spot")
                    elif len(wps) == 1:
                        cmds.append(f"chassis.pid_odom_set({wp(wps[0])}, true);")
                    else:
                        cmds.append("chassis.pid_odom_set({" + (",\n" + " " * 24).join(wp(w) for w in wps) + "}, true);")
                    if not last:
                        cmds.append("chassis.pid_wait();   // it changes direction here: a full stop")
                drive_cmd = "\n  ".join(cmds)
                if end_turn:
                    post_turn = [f"chassis.pid_turn_set({num(wrap(R.th[m1]), 1)}_deg, {TURN_SPEED});", TURN_WAIT]
                    post_h = wrap(R.th[m1])

            # the lift while driving: a raise that was waiting, then the height it is at on arrival (the pickup height for a pickup)
            def lift_line(h):   # a raise during a long drive waits until the robot is cruising, so its kick doesn't shove it while it speeds up
                if drive_cmd and h > commanded and length >= 12:
                    return f"auton::lift_after({LIFT_AFTER_IN}, {num(h)});   // raises once it is cruising"
                return f"lift::go_async({num(h)});   // starts the lift, the drive doesn't wait for it"
            if pending is not None:
                if drive_cmd:   # it was already going up as it left the stop: starts at the very beginning of the move, not after the last leg of it (mid comes after every leg)
                    first_move.insert(0, f"auton::lift_when({num(prev_pose[0])}, {num(prev_pose[1])}, {num(pending)});   // the lift was already going up when it left the stop")
                else:
                    mid.append(lift_line(pending))
                commanded, pending = pending, None
            target = R.lift_at(max(0, K["a"] - 5), max(0, K["a"] - 3))   # just before arriving: what the lift did on arrival is a pause action
            if pickup:   # the lift goes to the pickup height first (while it drives there): the lowest point it reaches right after the claw closes
                ci = close_ev[0][0]
                j, h = ci, R.lift[ci]
                while j + 1 < R.n and j - ci < 80 and R.lift[j + 1] <= R.lift[j] + 0.3:   # keeps going while it is still coming down (4 s at most)
                    j += 1
                target = R.lift_at(j, min(R.n - 1, j + 2)) if R.lift[j] < h - LIFT_STEP else h
            if abs(target - commanded) > LIFT_STEP:
                # the lift starts moving where the recording's lift started moving: a trigger at that spot on the path (the position, not a guess like 'after 4 in')
                ti = next((i for i in range(m0, m1 + 1) if abs(R.lift[i] - commanded) > LIFT_STEP), None) if prev is not None and drive_cmd else None
                if ti is not None:
                    first_move.insert(0, f"auton::lift_when({num(R.x[ti])}, {num(R.y[ti])}, {num(target)});   // the lift started moving at this spot in the recording")
                else:
                    mid.append(lift_line(target))
                commanded = target

            if start_turn_cmd:
                th, first, rev = start_turn_cmd
                if first and abs(wrap(th - (bearing((prev_pose[0], prev_pose[1]), first) + (180 if rev else 0)))) < HEADING_MIN:
                    t = f"chassis.pid_turn_set({{{num(first[0])}_in, {num(first[1])}_in}}, {'ez::rev' if rev else 'ez::fwd'}, {TURN_SPEED});"
                else:
                    t = f"chassis.pid_turn_set({num(wrap(th), 1)}_deg, {TURN_SPEED});"
                first_move += [t]
                if drive_cmd or not mid:
                    first_move += [TURN_WAIT]
            if pickup and drive_cmd and length >= 10 and start and not drive_rev:   # a long approach: the claw closes near the end of it, not at the start (it would arrive already shut)
                hh = math.radians(pose[2])
                first_move.append(f"auton::claw_close_when({num(pose[0] - 3.5 * math.sin(hh))}, {num(pose[1] - 3.5 * math.cos(hh))});  // closes 3.5 in before the pickup, in the background")
            elif pickup:
                first_move.append("claw::close();  // pulls in while it drives to the pickup")
            if drive_cmd:
                first_move.append(drive_cmd)
            out += first_move + mid
            if drive_cmd:
                out.append(wait)
            elif start_turn_cmd and mid:
                out += [TURN_WAIT]
            out += post_turn

        if start and K["still"] and 0 < k < len(kps) - 1 and fixable(R, start, pose):
            out.append("align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)")
        # what happens at this key point, in the order it happened
        acts = [(i, kind) for i, kind in K["events"]]
        base = commanded
        if K["still"] and K["b"] - K["a"] >= 2:
            post = R.lift_at(K["b"], min(R.n - 1, K["b"] + 3))   # where the lift ends up (a hair past the pause, it can still be moving)
            if abs(post - base) > LIFT_STEP:
                t_change = next((i for i in range(K["a"], K["b"] + 1) if abs(R.lift[i] - base) > LIFT_STEP), K["b"])
                acts.append((t_change, "lift", post))
        acts.sort(key=lambda a: a[0])
        for j, a in enumerate(acts):
            if a[1] == "close":
                out += [f"claw::grab({50 if K is kps[0] else 450});  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)", "claw::keep_closing();"]
            elif a[1] == "open":
                out.append("claw::open();")
            elif a[1] == "toggle":
                out.append("auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color")
            else:
                last = all(b[1] == "lift" for b in acts[j + 1:])
                if a[2] > commanded and last and k < len(kps) - 1:
                    pending = a[2]   # goes up while the next drive starts
                    continue
                out.append(f"lift::move_to({num(a[2])}{'' if a[2] > commanded else ', 800, 1.5'});")
                commanded = a[2]
        real_xy = (pose[0], pose[1]) if (drive_cmd or prev is None) else real_xy
        prev, prev_pose = K, pose

    body = "\n".join(l if l.startswith(" ") else "  " + l for l in out)
    head = f"// made by tools/path_to_auton.py from a {R.t[-1]:.1f} s recording, {len(kps)} key points. check every number on the robot\n// {summary}\n"
    import re as _re
    ls = body.split("\n")
    def _lw(l):
        m = _re.match(r"\s*auton::lift_when\(([-\d.]+), ([-\d.]+), ", l)
        return (float(m.group(1)), float(m.group(2))) if m else None
    ls = [l for i, l in enumerate(ls) if not (_lw(l) and i > 0 and _lw(ls[i - 1]) and math.hypot(_lw(l)[0] - _lw(ls[i - 1])[0], _lw(l)[1] - _lw(ls[i - 1])[1]) < 1.0)]   # two lift triggers on one spot fire together: the first line is the later move, keep it
    # two lift::go_async in a row: only the last one counts, drop the first
    ls = [l for i, l in enumerate(ls) if not (l.strip().startswith("lift::go_async") and i + 1 < len(ls) and ls[i + 1].strip().startswith("lift::go_async"))]
    # the claw is a spinning intake: it starts closing as soon as the robot has let go of the last score and backed off (close() waits out the open by itself), not 3.5 in before the pin
    out_l, last_open = [], None
    for l in ls:
        if l.strip() == "claw::open();":
            out_l.append(l)
            last_open = len(out_l)
        elif l.strip().startswith("auton::claw_close_when(") and last_open is not None:
            out_l.insert(last_open, "  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin")
            last_open = None
        else:
            out_l.append(l)
    ls = out_l
    body = "\n".join(ls)
    return f"{head}void {name}() {{\n{body}\n}}\n"


def compare(T, P):
    """T: what convert() filled in (where every key point was sent), P: the robot's own log of the run (a Rec). Returns the report lines:
    where each stop really was against where the code sent it, split into along the way it was travelling (- = short) and across it, and
    when the Brain had wall sensors, where the WALLS say it was (the odom can be wrong, the walls are the field)."""
    st, R = T["start"], T["R"]
    kp = keypoints(P)
    sens = P.sensors if P.sensors and P.d and P.d[0] else None
    lines = ["// REPLAY CHECK: where the robot really stopped against where the code sent it (inches, odom frame; along: - = SHORT of the target, + = past it; cross: + = right)"]
    along, cross, wall_diff, last, prev = [], [], [], -1, None
    for t in T["pts"]:
        tp = t["pose"]
        d = None
        if prev is not None and math.hypot(tp[0] - prev[0], tp[1] - prev[1]) > 1:
            L = math.hypot(tp[0] - prev[0], tp[1] - prev[1])
            d = ((tp[0] - prev[0]) / L, (tp[1] - prev[1]) / L)
        prev = tp
        if not t["still"] or d is None:
            continue
        c = sorted((math.hypot(kp_pose(P, K)[0] - tp[0], kp_pose(P, K)[1] - tp[1]), j) for j, K in enumerate(kp) if j > last and K["still"])
        if not c or c[0][0] > 15:
            lines.append(f"// key point {t['k']}: the replay never stopped near ({tp[0]:.1f}, {tp[1]:.1f})")
            continue
        last = c[0][1]
        K = kp[last]
        ap = kp_pose(P, K)
        ex, ey = ap[0] - tp[0], ap[1] - tp[1]
        a, cr = ex * d[0] + ey * d[1], ex * d[1] - ey * d[0]   # right of the direction (dx, dy) is (dy, -dx)
        w = ""
        if sens and st:
            rows = P.d[K["a"]:K["b"] + 1]
            r = []
            for s in range(len(sens)):
                v = sorted(x[s] for x in rows if x[s] > 0)
                r.append(v[len(v) // 2] / 25.4 if len(v) * 2 > len(rows) else -1)
            got = solve_pose(sens, r, to_field(st, *ap))
            if got:
                wx, wy = from_field(st, got[0][0], got[0][1])
                wa, wc = (wx - tp[0]) * d[0] + (wy - tp[1]) * d[1], (wx - tp[0]) * d[1] - (wy - tp[1]) * d[0]
                wall_diff.append(wa - a)
                w = f"   [walls say {abs(wa):.1f} in {'short' if wa < 0 else 'past'}, {abs(wc):.1f} in {'right' if wc > 0 else 'left'}]"
        what = "/".join(e[1] for e in t["events"]) or "stop"
        lines.append(f"// key point {t['k']} ({what}, {t['t']:.1f} s): wanted ({tp[0]:.1f}, {tp[1]:.1f}), stopped at ({ap[0]:.1f}, {ap[1]:.1f}): "
                     f"{abs(a):.1f} in {'SHORT' if a < 0 else 'past'}, {abs(cr):.1f} in {'right' if cr > 0 else 'left'}, heading {wrap(ap[2] - tp[2]):+.0f} deg{w}")
        along.append(a)
        cross.append(cr)
    if not along:
        return lines + ["// nothing to compare: the replay has no stop that matches a key point (is it the replay of this auton?)"]
    med = lambda v: sorted(v)[len(v) // 2]
    pts = list(zip(R.x, R.y))[::2]
    dev = []
    for x, y in zip(P.x[::2], P.y[::2]):   # how far the replay's path is from the recorded path, point to nearest segment
        best = 1e9
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            L2 = (x1 - x0) ** 2 + (y1 - y0) ** 2
            f = 0 if L2 == 0 else max(0, min(1, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / L2))
            best = min(best, math.hypot(x - x0 - f * (x1 - x0), y - y0 - f * (y1 - y0)))
        dev.append(best)
    n = len(along)
    bad = sum(1 for a, c in zip(along, cross) if math.hypot(a, c) > 0.5)
    lines.append(f"// summary: {bad} of {n} stops are more than 0.5 in from the target (by the odom). along the way: median {med(along):+.1f} in, worst {max(along, key=abs):+.1f} in. "
                 f"across: median {med(cross):+.1f} in, worst {max(cross, key=abs):+.1f} in. the replay stayed within {med(dev):.1f} in (median) / {max(dev):.1f} in (worst) of the recorded path")
    short, past, side = [a for a in along if a < -0.5], [a for a in along if a > 0.5], [c for c in cross if abs(c) > 0.5]
    if not bad:
        lines.append("// verdict: every stop is within 0.5 in of the target (by the odom)")
    if short:
        lines.append(f"// verdict: {len(short)} of {n} stops are SHORT, by {-sum(short) / len(short):.1f} in on average (worst {-min(short):.1f}). The odom exit conditions (default_constants in autons.cpp) let a stop"
                     " end 1 in away after 90 ms, or 3 in away after 250 ms, so a shortfall up to 3 in is the code quitting early. Tight stops (the default, 0.25 / 0.75 in) fix that: make sure the code was not generated with --loose and calls auton::tight_stops(true).")
    if past:
        lines.append(f"// verdict: {len(past)} of {n} stops go PAST the target, by {sum(past) / len(past):.1f} in on average (overshoot, or the odom reads low while driving: a tracking wheel slipping when it accelerates)")
    if side:
        lines.append(f"// verdict: {len(side)} of {n} stops are more than 0.5 in off to the side (worst {max(side, key=abs):+.1f} in): the heading while driving, or the path has a curve the code does not follow")
    if wall_diff:
        wm = med(wall_diff)
        lines.append(f"// walls vs odom: the walls put it {wm:+.1f} in along the way from where the odom says it is. " + (
            "the odom is off: a pod that drags or slips, the wheel diameter, or the heading. fix that before trusting any stop to 0.5 in." if abs(wm) > 0.7
            else "they agree within 0.7 in, so the odom is fine and the stop error is the controller's."))
    else:
        lines.append("// no wall readings at the stops, so I can't tell a controller that quits early from an odom that is wrong. The wall sensors would; or tape-measure the real stop and compare.")
    return lines


def selftest():
    import random
    global START_SIDE_SENSORS
    START_SIDE_SENSORS = True   # the made-up sensor layouts below test the solver with side sensors; the real default is checked at the marks test
    sys.argv.append("--no-landmarks")   # landmarks warp the recording in place; the tests below compare conversions of the same recording
    random.seed(1)
    rows, t = [], 0

    def add(x, y, th, lift, claw):
        nonlocal t
        rows.append([t, x + random.gauss(0, .15), y + random.gauss(0, .15), th + random.gauss(0, .3), lift, claw])
        t += 50

    for _ in range(20): add(0, 0, 0, 2, 0)                                  # standing at the start
    for i in range(30): add(0, i, 0, 2, 0)                                  # drives forward 30 in to a pickup
    for i in range(20): add(0, 30, 0, 2, 0)
    for i in range(20): add(0, 30, 0, 2, 1)                                 # claw closes there
    for i in range(20): add(0, 30, 0, 2 + i, 1)                             # then the lift goes up to 21
    for i in range(30): add(0, 30 - i * 0.7, 0, 21, 1)                      # backs up 20 in (reverse)
    for i in range(20): add(0, 10, 0, 21, 1)
    for i in range(18): add(0, 10, i * 5, 21, 1)                            # turns in place to 90
    for i in range(30): add(i * 0.8, 10, 90, 21, 1)                         # drives 24 in to the goal
    for i in range(20): add(23.2, 10, 90, 21 - i, 1)                        # lowers
    for i in range(20): add(23.2, 10, 90, 2, 0)                             # opens
    for i in range(20): add(23.2, 10, 90, 2, 2)                             # spins a toggle (claw bit 0 stays 0, bit 1 = toggle)
    for i in range(20): add(23.2, 10, 90, 2, 0)
    code = convert(Rec(rows), "test_auton")
    print(code)
    assert code.count("pid_odom_set") == 3 and "ez::rev" in code, "should find 2 forward drives and 1 reverse"
    assert "claw::grab(" in code and "claw::open()" in code
    assert code.count("auton::flip_toggles()") == 1, "one toggle spin = one flip"
    assert __import__("re").search(r"lift_when\([^)]*, 21", code).start() > code.index("claw::keep_closing()"), "the raise rides along with the next drive, after the grab"
    assert "pid_turn_set(90_deg" in code or "pid_turn_set({" in code
    assert f", {SLOW_SPEED}}}" in code, "the pickup is approached slowly"

    # backs up, then drives forward in one go: two drives with a full stop between, not one wrong-way drive
    vr, tt = [], 0
    def vadd(y, claw=0):
        nonlocal tt
        vr.append([tt, 0, y, 0, 2, claw]); tt += 50
    for _ in range(20): vadd(0)
    for i in range(20): vadd(-i * 0.6)
    for i in range(30): vadd(-12 + i * 0.6)
    for _ in range(20): vadd(6)
    vcode = convert(Rec(vr), "vee_test")
    assert "ez::rev" in vcode and "ez::fwd" in vcode and "changes direction" in vcode, vcode

    # field snapping: start at field (25.5, -10) facing up. the pickup at odom (0, 30) is field (25.5, 20): the pin at (23.32, 23.32) is 3.3 in ahead, 1.8 in to the side
    st = (25.5, -10, 0)
    assert all(abs(a - b) < 1e-9 for a, b in zip(from_field(st, *to_field(st, 3, 4, 0)[:2]), (3, 4)))
    sys.argv += ["--snap", "--no-landmarks"]
    snapped = convert(Rec(rows), "snap_test", start=st)
    sys.argv.remove("--snap"); sys.argv.remove("--no-landmarks")
    assert "pickup: pin at (23.32, 23.32)" in snapped and any(f"{v}_in, 30_in" in snapped for v in ("-2", "-1.9", "-2.2", "-2.1")), snapped
    assert "no single field element" in snapped, "the open at no goal is kept as recorded"
    # more readings: a second run 2 in to the right is averaged, one with different claw events is skipped
    shifted = Rec([[r[0], r[1] + 2, r[2], r[3], r[4], r[5]] for r in rows])
    other = Rec([[r[0], r[1], r[2], r[3], r[4], 0] for r in rows])
    merged = convert(Rec(rows), "merge_test", extra=[shifted, other])
    assert "2 run(s) averaged, 1 skipped" in merged and "up to 1.0 in" in merged, merged
    # a few lost rows are filled, a long hole is not
    got = {i: [i * 50, i, i, 0, 2, 0] for i in range(100)}
    for i in (10, 11, 40):
        del got[i]
    assert fill_holes(got, 100, [10, 11, 40])[10][1] == 10
    for i in range(50, 56):
        del got[i]
    assert fill_holes(got, 100, [10, 11, 40] + list(range(50, 56))) is None
    # two prints in one capture file (the second one backwards, with holes in both) merge into one recording, and two recordings are two readings
    import os, tempfile
    def body(rid, i):
        return f"D,{rid},{i},{i * 50},{i},{i * 2},0,200,0"
    def line(rid, i):
        return f"{body(rid, i)}*{fletcher16(body(rid, i)):04X}"
    text = ""
    for rid in (111, 222):
        tot = sum(fletcher16(body(rid, i)) for i in range(60)) & 0xFFFF
        text += f"REC_BEGIN,{rid},60\nSYNC\n" + "\n".join(line(rid, i) for i in range(60) if not (i % 7 == 0 and i % 5)) + f"\nREC_END,{rid},60,{tot}\n"
        text += f"REC_BEGIN,{rid},60\n" + "\n".join(line(rid, i) for i in range(59, -1, -1) if i % 5) + f"\nREC_END,{rid},60,{tot}\n"
    text += "garbage line\nD,333,1,2,3*00\n"
    flipped = line(111, 3).replace(",150,", ",105,")   # two digits swapped: a plain sum would miss this
    assert flipped != line(111, 3) and not line_ok(*flipped.rpartition("*")[::2]) and line_ok(body(111, 3), f"{sum(body(111, 3).encode()) & 0xFF:02X}")
    fd, tmp = tempfile.mkstemp(suffix=".csv")
    os.write(fd, text.encode()); os.close(fd)
    import io, contextlib
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        recs = load(tmp)
    os.remove(tmp)
    assert len(recs) == 2 and recs[0].n == 60, "both prints merged, every row back, two readings"
    assert buf.getvalue().count("verified: every row matches") == 2, buf.getvalue()
    # the link test: speeds that lost rows are called out, the fastest clean one is named
    lt = "".join(f"REC_BEGIN,{g},200\n" + "\n".join(line(g, i) for i in range(200 if g != 6 else 150)) + f"\nREC_END,{g},200,0\n" for g in (25, 12, 6, 1003))
    fd, tmp = tempfile.mkstemp(suffix=".csv")
    os.write(fd, lt.encode()); os.close(fd)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        linktest(tmp)
    os.remove(tmp)
    assert "LOST DATA" in buf.getvalue() and "fastest that lost nothing: 3 ms per row with blocking" in buf.getvalue(), buf.getvalue()
    # wall sensors: readings made from a known pose give it back from a rough prior, and something blocking one sensor is ignored
    sens = [(-3, -6, 180), (3, -6, 180), (-7, 0, 270)]
    true = (-60.0, -50.0, 0.0)   # heading is held to the prior (nothing on the robot can see it), so the test pose is square
    r = [predict(s, true) for s in sens]
    got, rms = solve_pose(sens, r, (-59.0, -49.5, 0.0))
    assert all(abs(a - b) < 0.1 for a, b in zip(got, true)), got
    got, rms = solve_pose(sens, [r[0], 40.0, r[2]], (-59.0, -49.5, 0.0))   # far from what the wall should read: ignored
    assert abs(got[0] - true[0]) < 0.3 and abs(got[1] - true[1]) < 0.3, got
    assert solve_pose(sens, [r[0], r[1] - 5.0, r[2]], (-59.0, -49.5, 0.0)) is None   # 5 in off: not ignored, but it disagrees with the others, so nothing is trusted
    # the Brain's columns and S line load, the true start is found, the generated code asks the sensors, and a second run started 1 in off lines up
    import re
    mm = [round(v * 25.4) for v in r]
    srows = [r6 + mm for r6 in rows]
    rec = Rec(srows)
    rec.sensors = sens
    code = convert(rec, "sens_test", start=(-59.0, -49.5, 0.0))
    assert "start measured with the wall sensors" in code and "align::start();" in code and "register it in auton_options" in code, code
    m = re.search(r'sens_test, toggles::BLUE, \{(-?[\d.]+), (-?[\d.]+), (-?[\d.]+)\}', code)
    assert m and all(abs(float(a) - b) < tol for a, b, tol in zip(m.groups(), true, (0.15, 0.15, 0.5))), code   # the sensors read whole mm: 0.4 deg at 6 in apart
    other_true = (-61.0, -50.0, 0.0)   # started 1 in to the left, so its odom is 1 in to the right of where the first run's is: the same spot, different numbers
    rec2 = Rec([[r6[0], r6[1] + 1, *r6[2:]] + [round(predict(s, other_true) * 25.4) for s in sens] for r6 in rows])
    rec2.sensors = sens
    merged = convert(rec, "sens_merge", start=(-59.0, -49.5, 0.0), extra=[rec2])
    assert "2 run(s) averaged" in merged and "disagree by up to 0.0 in" in merged or "disagree by up to 0.1 in" in merged, merged
    lines = [f"S,77,{','.join(f'{int(a * 10)},{int(b * 10)},{int(c * 10)}' for a, b, c in sens)}"]
    lines = [f"{lines[0]}*{fletcher16(lines[0]):04X}"]
    lines += [(lambda b: f"{b}*{fletcher16(b):04X}")(f"D,77,{i},{i * 50},{i},{i * 2},0,200,0,{mm[0]},{mm[1]},{mm[2]}") for i in range(20)]
    fd, tmp = tempfile.mkstemp(suffix=".csv")
    os.write(fd, ("REC_BEGIN,77,20\n" + "\n".join(lines) + "\nREC_END,77,20,0\n").encode()); os.close(fd)
    with contextlib.redirect_stdout(io.StringIO()):
        loaded = load(tmp)[0]
    os.remove(tmp)
    assert loaded.sensors == sens and loaded.d[0] == mm, (loaded.sensors, loaded.d[0])
    # replay check: a run that stops short is called out with how much, and the walls (when they have it) say whether the odom is right
    T = {}
    convert(Rec(rows), "cmp_test", targets=T)
    short = Rec([[r6[0], r6[1], r6[2] * 0.9, *r6[3:]] for r6 in rows])   # 10% short everywhere: the pickup at y = 30 ends at 27
    rep = "\n".join(compare(T, short))
    assert "3.0 in SHORT" in rep and "1 of 3 stops are SHORT, by 3.0 in" in rep and "tight stops" in rep.lower() and "3 of 3 stops are more than 0.5" in rep, rep
    assert "walls vs odom" not in rep and "no wall readings" in rep, rep
    exact = "\n".join(compare(T, Rec(rows)))
    assert "every stop is within 0.5 in" in exact, exact
    # start from the grabs: a robot that really started at `true` and grabbed three pins (claw at its center), found from a start 5 in and 4 deg off
    true = (61.0, 9.0, 270.0)
    stops = [(A_, A_), (B_, B_), (A_, 0.0)]
    rows, t = [], 0
    for fx, fy in stops:   # robot-frame position of each pin, then 12 rows holding it with the grip bit up
        h = math.radians(true[2])
        dx, dy = fx - true[0], fy - true[1]
        rx, ry = dx * math.cos(h) - dy * math.sin(h), dx * math.sin(h) + dy * math.cos(h)
        for k in range(60):
            rows.append([t * 50, rx, ry, 0.0, 5, 0 if k < 24 else 1 | 4])
            t += 1
    G = Rec(rows)
    assert len(grip_rows(G)) == 3, grip_rows(G)
    got, note = infer_start(G, (true[0] + 4.0, true[1] - 3.0, true[2] + 4.0), (0.0, 0.0))
    assert got and math.hypot(got[0] - true[0], got[1] - true[1]) < 1.0 and abs(got[2] - true[2]) < 1.5, (got, note)
    assert infer_start(Rec(rows[:60]), true, (0.0, 0.0))[0] is None   # one grab is not enough
    # marks: people stand next to the robot while it is pushed, so once a recording has marks only the marked rows' sensor readings count
    sens = [(0.25, -6.91, 180.0), (8.21, -6.54, 90.0), (-8.02, -6.6, 270.0)]
    truth = (62.0, 8.0, 270.0)
    good = [round(predict(q, truth) * 25.4) if predict(q, truth) < 20 else -1 for q in sens]   # what the sensors really read at the start
    mrows = []
    for i in range(80):
        moving = i >= 40
        d = [-1, -1, -1] if not 20 <= i < 30 else good   # rows 20..29 are the mark. the rest: nothing (the firmware logs -1 off a mark)
        if i == 5: d = [200, -1, 150]                    # ...but even a stray person's reading before the mark must not count
        mrows.append([i * 50, 0, (i - 40) * 0.5 if moving else 0, 0, 2, (8 if 20 <= i < 30 else 0), *d])
    mrec = Rec(mrows)
    mrec.sensors = sens
    START_SIDE_SENSORS = False
    mp, mnote = true_start(mrec, (61.95, 8.25, 270.0))
    assert mp and abs(mp[1] - 8.25) < 0.05, (mp, mnote)   # back sensor only: the sideways start is the one you gave
    assert mp and abs(mp[0] - truth[0]) < 0.3, (mp, mnote)
    assert fixable(mrec, truth, (0, 0, 0)) and not fixable(mrec, (0.0, 0.0, 0.0), (0, 0, 0)), "fix only where a wall is in range"
    late = Rec([[r[0], r[1], r[2], r[3], r[4], r[5] | (8 if 40 <= i < 50 else 0), *r[6:]] if True else r for i, r in enumerate(mrows)])
    late.mark = [1 if 60 <= i < 70 else 0 for i in range(80)]
    late.sensors = sens
    lp, lnote = true_start(late, (61.95, 8.25, 270.0))
    assert lp is None and "none at the start" in lnote, lnote
    sys.argv.remove("--no-landmarks")
    print("selftest ok")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
        sys.exit()
    argv = sys.argv[1:]
    if "--linktest" in argv:
        linktest([a for a in argv if not a.startswith("--")][0])
        sys.exit()
    FORCE = "--force" in argv
    speed, start = 110, None

    def option(flag, n):   # takes the flag and its n values out of argv
        i = argv.index(flag)
        vals = argv[i + 1:i + 1 + n]
        del argv[i:i + 1 + n]
        return vals
    if "--max-speed" in argv:
        speed = int(option("--max-speed", 1)[0])
    if "--start" in argv:   # field x, y (inches from the field center, +x right, +y up) and the direction the robot faces
        sx, sy, sd = option("--start", 3)
        start = (float(sx), float(sy), {"up": 0, "right": 90, "down": 180, "left": 270}.get(sd.lower()) if sd.lower() in ("up", "right", "down", "left") else float(sd))
    if "--claw" in argv:   # where the claw closes with the lift low, in inches right / forward of the odom center
        CLAW_LOW = tuple(float(v) for v in option("--claw", 2))
    if "--jerry" in argv:   # positions from a path.jerryio.com export. its start is the start
        JERRY, jh = load_jerry(option("--jerry", 1)[0])
        start = start or (JERRY[0][0], JERRY[0][1], float(jh))   # --start wins: where the robot REALLY starts decides where every drawn point lands
    last_only = "--last" in argv
    args = [a for a in argv if not a.startswith("--")]
    files = [a for a in args if Path(a).suffix == ".csv"]
    names = [a for a in args if a not in files]
    if not files:
        sys.exit(__doc__)
    runs = [r for f in files for r in load(f)]   # every complete recording in every file is one reading of the same auton
    replays = [r for r in runs if r.replay]      # the robot's own logs of running the code: not readings, they are checked against it
    runs = [r for r in runs if not r.replay]
    if not runs:
        sys.exit("only replay logs in those files: give the recording file(s) it was made from too (the code is rebuilt from them and the replay is checked against it)")
    if last_only:
        runs = runs[-1:]
    targets = {}
    MAP_MODE = "--map" in argv
    code = convert(runs[-1], names[0] if names else "recorded_auton", speed, start, runs[:-1], targets, "--loose" not in argv)
    if "--no-align" in argv:   # A/B test: the same auton with no wall-sensor start or fixes, only the odom
        code = "\n".join(l for l in code.split("\n") if not l.strip().startswith(("align::start", "align::fix")))
    print(code)
    if replays:
        print("\n".join(compare(targets, replays[-1])))
    out_path = Path(files[0]).with_suffix(".cpp")
    out_path.write_text(code)
    print(f"// also saved to {out_path}")

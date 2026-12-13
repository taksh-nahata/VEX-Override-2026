"""Draws the field (center 0,0, +x right, +y up, inches), the path drawn on path.jerryio.com and a recording, so they can be compared by eye.
python plot_map.py recording.csv path.jerryio.txt out.png [startX startY startHeading]"""
import math, sys
sys.path.insert(0, str(__import__("pathlib").Path(__file__).parent))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import path_to_auton as P

rec, jfile, out = sys.argv[1:4]
J, jh = P.load_jerry(jfile)
st = tuple(float(v) for v in sys.argv[4:7]) if len(sys.argv) > 6 else (J[0][0], J[0][1], float(jh))
R = P.load(rec)[-1]
kps = P.keypoints(R)
fig, ax = plt.subplots(figsize=(10, 10))
ax.set_xlim(-72, 72); ax.set_ylim(-72, 72); ax.set_aspect("equal"); ax.grid(alpha=.3)
ax.add_patch(plt.Rectangle((-70.2, -70.2), 140.4, 140.4, fill=False, lw=3, color="k"))
for n, x, y in P.GOALS:
    ax.add_patch(plt.Rectangle((x - 4, y - 4), 8, 8, color="tab:blue" if "blue" in n else "tab:red" if "red" in n else "k", alpha=.5))
    ax.text(x, y - 7, f"({x:.0f},{y:.0f})", ha="center", fontsize=7)
for x, y in P.PINS:
    ax.plot(x, y, "o", color="gold", mec="k", ms=6)
# the recording, as the odom says (start taken as st)
xy = [P.to_field(st, R.x[i], R.y[i], R.th[i]) for i in range(R.n)]
ax.plot([p[0] for p in xy], [p[1] for p in xy], "-", color="tab:green", lw=1.5, label=f"recording (start {st[0]:.1f},{st[1]:.1f} facing {st[2]:.0f})")
for k, K in enumerate(kps):
    fx, fy, fh = P.to_field(st, *P.kp_pose(R, K))
    ax.plot(fx, fy, "s", color="tab:green", ms=8)
    ax.annotate(f"r{k}", (fx, fy), xytext=(4, 4), textcoords="offset points", color="tab:green", fontsize=9)
    h = math.radians(fh)
    ax.arrow(fx, fy, 6 * math.sin(h), 6 * math.cos(h), color="tab:green", head_width=1.5)   # the way it faces
# the drawn path
ax.plot([p[0] for p in J], [p[1] for p in J], "--o", color="tab:purple", label="drawn on jerry.io", ms=7)
for k, (x, y) in enumerate(J):
    ax.annotate(f"J{k}", (x, y), xytext=(-14, -12), textcoords="offset points", color="tab:purple", fontsize=10, weight="bold")
ax.legend(loc="lower left")
ax.set_title("green = what the odom recorded, purple = what you drew. arrows = which way the robot faces")
fig.savefig(out, dpi=80, bbox_inches="tight")
print("saved", out)

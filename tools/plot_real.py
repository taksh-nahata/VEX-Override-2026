import math, sys
sys.path.insert(0, "tools")
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt, matplotlib.image as mpimg
import path_to_auton as P
img = mpimg.imread("C:/Users/taksh/AppData/Local/Temp/claude/cd5b318a08f39982/d6913521-d1f1-4915-a2ab-d5b22404190a/images/3.png")
H, W = img.shape[:2]
sc, cx, cy = 3.08, 390, 236   # px per inch, and the pixel of field (0, 0): from the goal squares
ext = [(0 - cx) / sc, (W - cx) / sc, (cy - H) / sc, (cy - 0) / sc]
J, jh = P.load_jerry("C:/Users/taksh/Documents/path.jerryio.txt")
st = (J[0][0], J[0][1], float(jh))
R = P.load("replay.csv")[-1]; kps = P.keypoints(R)
fig, ax = plt.subplots(figsize=(11, 9))
ax.imshow(img, extent=ext)
ax.set_xlim(8, 74); ax.set_ylim(-12, 56); ax.set_aspect("equal"); ax.grid(alpha=.25)
for k, (x, y) in enumerate(J):
    ax.plot(x, y, "o", color="magenta", ms=9, mec="w"); ax.annotate(f"J{k}", (x, y), xytext=(5, -13), textcoords="offset points", color="magenta", weight="bold", fontsize=12)
    if k:
        a = P.kp_pose(R, kps[k]); h = math.radians(P.to_field(st, *a)[2])
        ax.plot(x + 7 * math.sin(h), y + 7 * math.cos(h), "x", color="cyan", ms=10, mew=3)   # claw 7 in ahead of the drawn center, at the recorded heading
xy = [P.to_field(st, R.x[i], R.y[i], 0) for i in range(R.n)]
ax.plot([p[0] for p in xy], [p[1] for p in xy], "-", color="lime", lw=1.2)
for k, K in enumerate(kps):
    fx, fy, fh = P.to_field(st, *P.kp_pose(R, K)); ax.plot(fx, fy, "s", color="lime", ms=7, mec="k"); ax.annotate(f"r{k}", (fx, fy), xytext=(4, 4), textcoords="offset points", color="lime", fontsize=10)
ax.set_title("magenta J = your drawn robot-center points, cyan x = where a claw 7 in ahead would land, green = recording")
fig.savefig("map_real.png", dpi=90, bbox_inches="tight")

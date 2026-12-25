# same filter as align.cpp's track_task, against a made-up run: drifting odom, noisy and biased sensors, some readings blocked
import random, math
H = 70.2; S = [(0.25, -6.91, 180), (8.21, -6.54, 90), (-8.02, -6.60, 270)]
def cast(px, py, a):
    dx, dy = math.sin(math.radians(a)), math.cos(math.radians(a)); t = 1e9
    if abs(dx) > 1e-9: t = min(t, ((H if dx > 0 else -H) - px) / dx)
    if abs(dy) > 1e-9: t = min(t, ((H if dy > 0 else -H) - py) / dy)
    return t
def predict(i, x, y, h):
    sx, sy, d = S[i]; r = math.radians(h)
    return cast(x + sx*math.cos(r) + sy*math.sin(r), y - sx*math.sin(r) + sy*math.cos(r), h + d)
def run(seed, on):
    rnd = random.Random(seed); bias = [1 + rnd.gauss(0, 0.015) for _ in S]
    scale = 1 + rnd.gauss(0, 0.015); skew = rnd.gauss(0, 1.0)
    tx, ty, th = 55.0, 0.0, 0.0; ex, ey = tx, ty; P = [0.25, 0.0, 0.25]; lx, ly = ex, ey; errs = []
    goal = (rnd.uniform(-58, 58), rnd.uniform(-58, 58))
    for n in range(2400):
        if math.hypot(goal[0]-tx, goal[1]-ty) < 2: goal = (rnd.uniform(-58, 58), rnd.uniform(-58, 58))
        th = math.degrees(math.atan2(goal[0]-tx, goal[1]-ty)) if rnd.random() < 0.9 else th
        step = 1.2
        dx, dy = step*math.sin(math.radians(th)), step*math.cos(math.radians(th))
        tx += dx; ty += dy
        a = math.radians(th + skew)
        ex += step*scale*math.sin(a); ey += step*scale*math.cos(a); P[0] += 0.003*step; P[2] += 0.003*step
        if on and math.hypot(ex-lx, ey-ly) >= 2:
            lx, ly = ex, ey
            fx, fy, h = ex, ey, th + rnd.gauss(0, 0.5)
            for i in range(3):
                z = predict(i, tx, ty, th) * bias[i] + rnd.gauss(0, 0.25)
                if rnd.random() < 0.15: z *= rnd.random()   # something in the way
                if z > 40 or z < 0 or abs(math.remainder(h + S[i][2], 90)) > 25: continue
                w = predict(i, fx, fy, h)
                Hx = (predict(i, fx+0.01, fy, h) - w)/0.01; Hy = (predict(i, fx, fy+0.01, h) - w)/0.01
                sd = 0.6 + 0.04*max(0, z-8)
                PHx = P[0]*Hx + P[1]*Hy; PHy = P[1]*Hx + P[2]*Hy; V = Hx*PHx + Hy*PHy + sd*sd; e = z - w
                if e*e > 9*V: continue
                Kx, Ky = PHx/V, PHy/V
                fx += Kx*e; fy += Ky*e; ex += Kx*e; ey += Ky*e; lx += Kx*e; ly += Ky*e
                P[0] -= Kx*PHx; P[1] -= Kx*PHy; P[2] -= Ky*PHy
        errs.append(math.hypot(ex-tx, ey-ty))
    return sum(errs)/len(errs), errs[-1]
results = {}
for on in (False, True):
    r = [run(s, on) for s in range(200)]
    mean = sorted(a for a, _ in r); end = sorted(b for _, b in r)
    results[on] = mean[100]
    print("kalman" if on else "odom only", "typical error %.2f in, at the end %.2f in (worst 5%% %.2f)" % (mean[100], end[100], end[190]))
assert results[True] < 0.9 * results[False], "the filter should beat odom alone"

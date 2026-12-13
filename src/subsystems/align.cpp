#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace align {

// START ALIGNMENT. The distance sensors (globals.hpp) look at the field walls. The field is a square, so what each sensor should read from any pose
// is a ray cast against 4 walls. solve() finds the pose that best explains the readings (a few Gauss-Newton steps, held near the pose the auton
// is supposed to start at, so a direction the sensors can't see, like heading with only perpendicular sensors, just stays at the expected value).
// tools/path_to_auton.py has the same solver (keep them the same): it uses it on the readings the recorder logs to find the TRUE start of a recording.
constexpr double PI = 3.14159265358979;
constexpr double GATE_IN = 12;     // a reading this far from what the expected pose predicts is something else (a goal, a pin, a robot): ignored
constexpr double RMS_OK_IN = 1.5;  // the readings must agree with each other this well, or nothing is trusted
constexpr double MAX_SHIFT_IN = 6, MAX_TURN_DEG = 12;   // a start error bigger than this is not corrected (the robot is just in the wrong place)
constexpr double OK_IN = 0.5, OK_DEG = 1.5;             // inside this the screen says OK
constexpr double HOLD = 1e-4;     // how hard the solution is held to the expected pose

Pose expected = {NAN, NAN, NAN};
static pros::Distance* sensors[ALIGN_N];

void initialize() {
  for (int i = 0; i < ALIGN_N; i++)
    if (ALIGN_SENSORS[i].port > 0) sensors[i] = new pros::Distance(ALIGN_SENSORS[i].port);
}

bool installed() {
  for (int i = 0; i < ALIGN_N; i++)
    if (sensors[i]) return true;
  return false;
}

int raw_mm(int i) {
  if (i < 0 || i >= ALIGN_N || !sensors[i]) return -1;
  int mm = sensors[i]->get();
  return mm <= 0 || mm >= 2000 ? -1 : mm;   // 9999 / PROS_ERR = nothing in range
}

// how far a ray from (px, py) pointing at ang_deg goes before it hits a wall
static double cast(double px, double py, double ang_deg) {
  double a = ang_deg * PI / 180, dx = std::sin(a), dy = std::cos(a), t = 1e9;
  if (dx > 1e-9) t = std::fmin(t, (FIELD_HALF_IN - px) / dx);
  else if (dx < -1e-9) t = std::fmin(t, (-FIELD_HALF_IN - px) / dx);
  if (dy > 1e-9) t = std::fmin(t, (FIELD_HALF_IN - py) / dy);
  else if (dy < -1e-9) t = std::fmin(t, (-FIELD_HALF_IN - py) / dy);
  return t;
}

static double predict(int i, const Pose& p) {
  double h = p.h * PI / 180;
  const AlignSensor& s = ALIGN_SENSORS[i];
  return cast(p.x + s.x * std::cos(h) + s.y * std::sin(h), p.y - s.x * std::sin(h) + s.y * std::cos(h), p.h + s.deg);
}

bool solve(const double* r, Pose prior, Pose& out, double& rms) {
  bool use[ALIGN_N];
  int n = 0;
  for (int i = 0; i < ALIGN_N; i++) {
    use[i] = r[i] > 0 && std::fabs(r[i] - predict(i, prior)) < GATE_IN;
    n += use[i];
  }
  if (n < 1) return false;
  Pose p = prior;
  for (int it = 0; it < 15; it++) {
    double A[3][4] = {};   // the normal equations, with the hold toward the prior
    double v[3] = {p.x, p.y, p.h}, v0[3] = {prior.x, prior.y, prior.h};
    for (int i = 0; i < ALIGN_N; i++) {
      if (!use[i]) continue;
      double e = r[i] - predict(i, p), J[3];
      for (int k = 0; k < 3; k++) {
        double w[3] = {v[0], v[1], v[2]};
        w[k] += 1e-3;
        J[k] = (predict(i, {w[0], w[1], w[2]}) - predict(i, p)) / 1e-3;
      }
      for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 3; b++) A[a][b] += J[a] * J[b];
        A[a][3] += J[a] * e;
      }
    }
    for (int a = 0; a < 3; a++) {
      A[a][a] += HOLD;
      A[a][3] -= HOLD * (v[a] - v0[a]);
    }
    for (int c = 0; c < 3; c++) {   // gaussian elimination
      int m = c;
      for (int a = c + 1; a < 3; a++)
        if (std::fabs(A[a][c]) > std::fabs(A[m][c])) m = a;
      for (int b = 0; b < 4; b++) std::swap(A[c][b], A[m][b]);
      if (std::fabs(A[c][c]) < 1e-12) return false;
      for (int a = c + 1; a < 3; a++) {
        double f = A[a][c] / A[c][c];
        for (int b = c; b < 4; b++) A[a][b] -= f * A[c][b];
      }
    }
    double d[3];
    for (int a = 2; a >= 0; a--) {
      d[a] = A[a][3];
      for (int b = a + 1; b < 3; b++) d[a] -= A[a][b] * d[b];
      d[a] /= A[a][a];
    }
    p = {p.x + d[0], p.y + d[1], p.h + d[2]};
    if (std::fabs(d[0]) + std::fabs(d[1]) + std::fabs(d[2]) < 1e-4) break;
  }
  double ss = 0;
  int m = 0;
  for (int i = 0; i < ALIGN_N; i++)
    if (use[i]) {
      double e = r[i] - predict(i, p);
      ss += e * e;
      m++;
    }
  rms = std::sqrt(ss / m);
  out = p;
  return std::isfinite(rms) && rms < RMS_OK_IN;
}

// median of a few readings of each sensor, in inches (-1 = nothing)
static void read_all(double* r, int samples) {
  for (int i = 0; i < ALIGN_N; i++) r[i] = -1;
  int v[ALIGN_N][9];
  samples = samples > 9 ? 9 : samples;
  for (int s = 0; s < samples; s++) {
    for (int i = 0; i < ALIGN_N; i++) v[i][s] = raw_mm(i);
    if (s + 1 < samples) pros::delay(20);
  }
  for (int i = 0; i < ALIGN_N; i++) {
    int good[9], g = 0;
    for (int s = 0; s < samples; s++)
      if (v[i][s] > 0) good[g++] = v[i][s];
    if (g * 2 <= samples) continue;   // it saw something on fewer than half the readings
    for (int a = 1; a < g; a++)
      for (int b = a; b > 0 && good[b] < good[b - 1]; b--) std::swap(good[b], good[b - 1]);
    r[i] = good[g / 2] / 25.4;
  }
}

// the robot's pose relative to where it should be, in the start frame of the auton (x right, y forward, heading): what the odom has to be set to
static bool error(const double* r, double& ox, double& oy, double& oh, double& rms) {
  if (!std::isfinite(expected.x) || !std::isfinite(expected.y) || !std::isfinite(expected.h)) return false;
  Pose got;
  if (!solve(r, expected, got, rms)) return false;
  double dx = got.x - expected.x, dy = got.y - expected.y, h = expected.h * PI / 180;
  ox = dx * std::cos(h) - dy * std::sin(h);
  oy = dx * std::sin(h) + dy * std::cos(h);
  oh = std::remainder(got.h - expected.h, 360.0);
  return true;
}

static void set_start_pose() {
  double r[ALIGN_N], ox, oy, oh, rms;
  bool have = installed();
  if (have) read_all(r, 5);
  if (!have || !error(r, ox, oy, oh, rms)) {
    chassis.odom_xyt_set(0.0, 0.0, 0.0);
    return;
  }
  if (std::hypot(ox, oy) > MAX_SHIFT_IN || std::fabs(oh) > MAX_TURN_DEG) {
    chassis.odom_xyt_set(0.0, 0.0, 0.0);   // too far off to be a small error: the robot is in the wrong place, don't chase it
    pros::screen::print(TEXT_MEDIUM, 4, "ALIGN off by %.1f in %.0f deg: NOT corrected        ", std::hypot(ox, oy), oh);
    return;
  }
  chassis.odom_xyt_set(ox, oy, oh);
  pros::screen::print(TEXT_MEDIUM, 4, "ALIGN corrected x %+.1f y %+.1f turn %+.1f        ", ox, oy, oh);
}

bool field_start(Pose& out) {
  if (!std::isfinite(expected.x) || !std::isfinite(expected.y) || !std::isfinite(expected.h)) return false;
  out = expected;
  if (!installed()) return true;
  double r[ALIGN_N], rms;
  Pose got;
  read_all(r, 5);
  if (solve(r, expected, got, rms)) out = got;
  return true;
}

// first line of a generated auton: sets the odom, then starts logging the run (the replay log, see recorder.cpp)
void start() {
  set_start_pose();
  recorder::replay_begin();
}

void line(char* buf, std::size_t n) {
  double r[ALIGN_N], ox, oy, oh, rms;
  read_all(r, 1);
  if (!error(r, ox, oy, oh, rms)) {
    std::snprintf(buf, n, "ALIGN %s  mm %d %d %d        ", std::isfinite(expected.x) ? "no good reading" : "no start pose", raw_mm(0), raw_mm(1), raw_mm(2));
    return;
  }
  if (std::hypot(ox, oy) < OK_IN && std::fabs(oh) < OK_DEG) {
    std::snprintf(buf, n, "ALIGN OK  (off %.1f in %.1f deg)        ", std::hypot(ox, oy), oh);
    return;
  }
  // the robot is at (ox, oy) from where it should be: say how to move it back
  std::snprintf(buf, n, "ALIGN %s %.1f %s %.1f turn %s %.1f        ", ox > 0 ? "left" : "right", std::fabs(ox), oy > 0 ? "back" : "fwd", std::fabs(oy),
                oh > 0 ? "ccw" : "cw", std::fabs(oh));
}

}  // namespace align

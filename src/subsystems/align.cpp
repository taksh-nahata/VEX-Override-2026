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
constexpr double MAX_USE_IN = 20;  // a reading farther than this is not used: the sensor is about +-15 mm under 200 mm but about 5% above it (3 in at 60 in), worse than the odom (tools/sim_walls.py)
constexpr double RMS_OK_IN = 1.5; // the readings must agree with each other this well, or nothing is trusted
constexpr double MAX_SHIFT_IN = 10, MAX_TURN_DEG = 12;   // a start error bigger than this is not corrected (the robot is just in the wrong place)
constexpr double OK_IN = 0.5, OK_DEG = 1.5;             // inside this the screen says OK
constexpr double HOLD[3] = {1e-4, 1e-4, 0.1};   // how hard x, y, heading are held to the expected pose. heading is held hard: a left and a right sensor face opposite ways along one line, so together they can't see heading (it only shows up as noise in y), and the IMU knows it far better
// LANDMARKS for the START solve: the items on the 4 walls, from the field CAD (Field Assembly.step, 2026-12-19), same as WALL_ITEMS in path_to_auton.py. At each of the 8 spots
// (23.32 in either side of a wall's middle) there is a block of 3 cups (9.48 wide, 3.15 deep, 0 to 6.48 tall) with a PIN (3.16 wide, 3.02 deep, 3.35 to 9.84 tall) on the
// middle cup, plus 4 corner match loaders. A ray hits a box only if the sensor's height (AlignSensor::z) is inside the box's height: the side sensors are above the cups, so they see the pins.
constexpr double LM_GATE_IN = 4, LM_MAX_USE_IN = 25, LM_MAX_MOVE_IN = 4;
struct Box { double x0, x1, y0, y1, z0, z1; };
static constexpr int N_BOX = 8 * 2 + 4;
static const Box* boxes() {
  static Box b[N_BOX];
  static bool built = false;
  if (!built) {
    int n = 0;
    const int side[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& s : side)
      for (double c : {-23.32, 23.32})
        for (int k = 0; k < 2; k++) {
          double depth = k ? 3.02 : 3.15, width = k ? 3.16 : 9.48, z0 = k ? 3.35 : 0.0, z1 = k ? 9.84 : 6.48;
          double tx = -s[1], ty = s[0];
          double ax = s[0] * FIELD_HALF_IN + tx * (c - width / 2), ay = s[1] * FIELD_HALF_IN + ty * (c - width / 2);
          double bx = s[0] * (FIELD_HALF_IN - depth) + tx * (c + width / 2), by = s[1] * (FIELD_HALF_IN - depth) + ty * (c + width / 2);
          b[n++] = {std::fmin(ax, bx), std::fmax(ax, bx), std::fmin(ay, by), std::fmax(ay, by), z0, z1};
        }
    for (int sx = -1; sx <= 1; sx += 2)
      for (int sy = -1; sy <= 1; sy += 2)
        b[n++] = {std::fmin(sx * 66.46, sx * 70.2), std::fmax(sx * 66.46, sx * 70.2), std::fmin(sy * 56.35, sy * 61.18), std::fmax(sy * 56.35, sy * 61.18), 0.0, 14.1};
    built = true;
  }
  return b;
}

Pose expected = {NAN, NAN, NAN};
static pros::Distance* sensors[ALIGN_N];

static void snap_task();
static void track_task();
static volatile bool track_on = false;

void initialize() {
  for (int i = 0; i < ALIGN_N; i++)
    if (ALIGN_SENSORS[i].port > 0) sensors[i] = new pros::Distance(ALIGN_SENSORS[i].port);
  static pros::Task snap(snap_task);
  static pros::Task tracker(track_task);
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
static double cast(double px, double py, double ang_deg, bool lm, double z) {
  double a = ang_deg * PI / 180, dx = std::sin(a), dy = std::cos(a), t = 1e9;
  if (lm)
    for (int i = 0; i < N_BOX; i++) {   // the wall items: the ray stops at the first box at the sensor's height that it enters
      const Box& b = boxes()[i];
      if (z < b.z0 || z > b.z1) continue;
      double lo = -1e9, hi = 1e9;
      const double p0[2] = {px, py}, d0[2] = {dx, dy}, a0[2] = {b.x0, b.y0}, a1[2] = {b.x1, b.y1};
      for (int k = 0; k < 2; k++) {
        if (std::fabs(d0[k]) < 1e-9) {
          if (p0[k] < a0[k] || p0[k] > a1[k]) lo = 1e9, hi = -1e9;
        } else {
          double u = (a0[k] - p0[k]) / d0[k], v = (a1[k] - p0[k]) / d0[k];
          lo = std::fmax(lo, std::fmin(u, v));
          hi = std::fmin(hi, std::fmax(u, v));
        }
      }
      if (lo > 0 && lo <= hi) t = std::fmin(t, lo);
    }
  if (dx > 1e-9) t = std::fmin(t, (FIELD_HALF_IN - px) / dx);
  else if (dx < -1e-9) t = std::fmin(t, (-FIELD_HALF_IN - px) / dx);
  if (dy > 1e-9) t = std::fmin(t, (FIELD_HALF_IN - py) / dy);
  else if (dy < -1e-9) t = std::fmin(t, (-FIELD_HALF_IN - py) / dy);
  return t;
}

static double predict(int i, const Pose& p, bool lm = false) {
  double h = p.h * PI / 180;
  const AlignSensor& s = ALIGN_SENSORS[i];
  return cast(p.x + s.x * std::cos(h) + s.y * std::sin(h), p.y - s.x * std::sin(h) + s.y * std::cos(h), p.h + s.deg, lm, s.z);
}

bool solve(const double* r, Pose prior, Pose& out, double& rms, bool lm) {
  bool use[ALIGN_N];
  int n = 0;
  for (int i = 0; i < ALIGN_N; i++) {
    use[i] = r[i] > 0 && r[i] < (lm ? LM_MAX_USE_IN : MAX_USE_IN) && std::fabs(r[i] - predict(i, prior, lm)) < (lm ? LM_GATE_IN : GATE_IN);
    n += use[i];
  }
  if (n < 1) return false;
  Pose p = prior;
  for (int it = 0; it < 15; it++) {
    double A[3][4] = {};   // the normal equations, with the hold toward the prior
    double v[3] = {p.x, p.y, p.h}, v0[3] = {prior.x, prior.y, prior.h};
    for (int i = 0; i < ALIGN_N; i++) {
      if (!use[i]) continue;
      double e = r[i] - predict(i, p, lm), J[3];
      for (int k = 0; k < 3; k++) {
        double w[3] = {v[0], v[1], v[2]};
        w[k] += 1e-3;
        J[k] = (predict(i, {w[0], w[1], w[2]}, lm) - predict(i, p, lm)) / 1e-3;
      }
      for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 3; b++) A[a][b] += J[a] * J[b];
        A[a][3] += J[a] * e;
      }
    }
    for (int a = 0; a < 3; a++) {
      A[a][a] += HOLD[a];
      A[a][3] -= HOLD[a] * (v[a] - v0[a]);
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
    for (double& v : d) v = std::fmax(-2.0, std::fmin(2.0, v));   // small steps: a reading that flips between a landmark and the wall must not throw it across the field
    p = {p.x + d[0], p.y + d[1], p.h + d[2]};
    if (std::fabs(d[0]) + std::fabs(d[1]) + std::fabs(d[2]) < 1e-4) break;
  }
  double ss = 0;
  int m = 0;
  for (int i = 0; i < ALIGN_N; i++)
    if (use[i]) {
      double e = r[i] - predict(i, p, lm);
      ss += e * e;
      m++;
    }
  rms = std::sqrt(ss / m);
  out = p;
  return std::isfinite(rms) && rms < RMS_OK_IN;
}

// the START solve: the walls first, then the pins and cups on the walls as landmarks (they may only refine it, by up to LM_MAX_MOVE_IN)
static bool solve_start(const double* r, Pose prior, Pose& out, double& rms) {
  Pose p1, p2;
  double rms1, rms2;
  bool a = solve(r, prior, p1, rms1, false);
  bool b = solve(r, a ? p1 : prior, p2, rms2, true);
  if (b && (!a || std::hypot(p2.x - p1.x, p2.y - p1.y) < LM_MAX_MOVE_IN)) { out = p2; rms = rms2; return true; }
  out = p1;
  rms = rms1;
  return a;
}

// the START solve for a robot put down by hand, up to START_SEARCH_IN from where it should be: try every pose on a grid around the expected one, score each by how
// well the walls AND the pins/cups on them explain the readings (a reading that matches nothing costs a fixed amount, so one bad sensor can't win), then refine the
// best with solve(). a start 4 in off is no longer "too far" for the landmark pass the way it was when the landmarks could only nudge the wall solve by 4 in.
constexpr double START_SEARCH_IN = 10, START_SEARCH_DEG = 0, GRID_IN = 0.5, GRID_DEG = 2, CAP_IN = 3;
// false: the start is corrected with the BACK sensor only. At the start the side sensors look along the wall at the edges of the cups and pins, so their
// readings jump with how a cup is turned (real runs: 520 vs 615 mm from the same spot) and shifted the start 0 to 2 in sideways. Sideways = how you place it.
constexpr bool START_SIDE_SENSORS = false;
static bool solve_start_wide(const double* raw, Pose prior, Pose& out, double& rms) {
  double r[ALIGN_N];
  for (int i = 0; i < ALIGN_N; i++) r[i] = START_SIDE_SENSORS || ALIGN_SENSORS[i].deg == 180.0 ? raw[i] : -1;
  Pose best = prior;
  double best_c = 1e18;
  int inl = 0;
  for (double dx = -START_SEARCH_IN; dx <= START_SEARCH_IN; dx += GRID_IN)
    for (double dy = -START_SEARCH_IN; dy <= START_SEARCH_IN; dy += GRID_IN)
      for (double dh = -START_SEARCH_DEG; dh <= START_SEARCH_DEG; dh += GRID_DEG) {
        Pose p = {prior.x + dx, prior.y + dy, prior.h + dh};
        double c = 0.002 * (dx * dx + dy * dy + dh * dh);   // ties (a direction no sensor sees) go to the expected pose
        for (int i = 0; i < ALIGN_N; i++)
          if (r[i] > 0 && r[i] < LM_MAX_USE_IN) {
            double e = r[i] - predict(i, p, true);
            c += std::fmin(e * e, CAP_IN * CAP_IN);
          }
        if (c < best_c) best_c = c, best = p;
      }
  inl = 0;
  for (int i = 0; i < ALIGN_N; i++)
    if (r[i] > 0 && r[i] < LM_MAX_USE_IN && std::fabs(r[i] - predict(i, best, true)) < 1.5) inl++;
  if (inl >= 1 && solve(r, best, out, rms, true)) return true;
  return solve_start(r, prior, out, rms);   // nothing fit: the old walls-first solve around the expected pose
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
static bool error(const double* r, double& ox, double& oy, double& oh, double& rms, Pose* field = nullptr) {
  if (!std::isfinite(expected.x) || !std::isfinite(expected.y) || !std::isfinite(expected.h)) return false;
  Pose got;
  if (!solve_start_wide(r, expected, got, rms)) return false;
  if (field) *field = got;
  double dx = got.x - expected.x, dy = got.y - expected.y, h = expected.h * PI / 180;
  ox = dx * std::cos(h) - dy * std::sin(h);
  oy = dx * std::sin(h) + dy * std::cos(h);
  oh = std::remainder(got.h - expected.h, 360.0);
  return true;
}

static void set_start_pose() {
  double r[ALIGN_N], ox, oy, oh, rms;
  Pose got_field = {0, 0, 0};
  bool have = installed();
  if (have) read_all(r, 5);
  if (!have || !error(r, ox, oy, oh, rms, &got_field)) {
    chassis.odom_xyt_set(0.0, 0.0, 0.0);
    return;
  }
  if (std::hypot(ox, oy) > MAX_SHIFT_IN || std::fabs(oh) > MAX_TURN_DEG) {
    chassis.odom_xyt_set(0.0, 0.0, 0.0);   // too far off to be a small error: the robot is in the wrong place, don't chase it
    pros::screen::print(TEXT_MEDIUM, 2, "ALIGN off by %.1f in %.0f deg: NOT corrected        ", std::hypot(ox, oy), oh);
    return;
  }
  chassis.odom_xyt_set(ox, oy, oh);
  pros::screen::print(TEXT_MEDIUM, 2, "START x %.1f y %.1f h %.0f (moved %.1f in)      ", got_field.x, got_field.y, std::fmod(got_field.h + 360, 360), std::hypot(ox, oy));
}

bool field_start(Pose& out) {   // the nominal start: the selected auton's, or the default one
  bool known = std::isfinite(expected.x) && std::isfinite(expected.y) && std::isfinite(expected.h);
  Pose prior = known ? expected : DEFAULT_START;   // an auton with no start of its own (a recording): the default start
  out = prior;   // never reads the sensors: this runs when you start a recording, with people standing next to the robot. the converter measures the real start from the reading you take with DOWN (recorder::mark)
  return true;
}

// WALL SNAP. constants: stood still this long, slower than this, then one reading round (median of 3). a correction bigger than SNAP_MAX_IN is more
// likely a goal or a pin in front of the wall than odom drift, so it is ignored. half the correction is applied each time (it settles in a few rounds).
constexpr std::uint32_t SNAP_STILL_MS = 200;
constexpr double SNAP_MAX_IPS = 3, SNAP_MAX_DPS = 10, SNAP_MAX_IN = 3, SNAP_GAIN = 0.5, SNAP_MAX_OFF_DEG = 25;
static volatile bool snap_on = false;
static Pose snap_origin = {0, 0, 0};

void snap_begin(Pose origin) {
  snap_origin = origin;
  snap_on = WALL_SNAP_ON && installed();
}

void snap_end() { snap_on = false; }

static void snap_task() {
  double px = 0, py = 0, pt = 0;
  std::uint32_t last = 0, still_since = 0;
  bool have_prev = false;
  while (true) {
    pros::delay(25);
    if (!snap_on) { have_prev = false; continue; }
    std::uint32_t now = pros::millis();
    double x = chassis.odom_x_get(), y = chassis.odom_y_get(), t = chassis.odom_theta_get();
    if (!have_prev) still_since = now;
    else {
      double dt = (now - last) / 1000.0;
      if (std::hypot(x - px, y - py) / dt > SNAP_MAX_IPS || std::fabs(t - pt) / dt > SNAP_MAX_DPS) still_since = now;   // moving or turning
    }
    px = x; py = y; pt = t; last = now; have_prev = true;
    if (now - still_since < SNAP_STILL_MS) continue;
    still_since = now;   // after a correction, wait another still period so the next reading is of the corrected odom

    double h0 = snap_origin.h * PI / 180;   // the odom pose in the field frame
    Pose prior = {snap_origin.x + x * std::cos(h0) + y * std::sin(h0), snap_origin.y - x * std::sin(h0) + y * std::cos(h0), snap_origin.h + t};
    double r[ALIGN_N];
    read_all(r, 3);
    for (int i = 0; i < ALIGN_N; i++)   // a sensor that is not square to a wall (more than 25 degrees off) reads garbage
      if (std::fabs(std::remainder(prior.h + ALIGN_SENSORS[i].deg, 90.0)) > SNAP_MAX_OFF_DEG) r[i] = -1;
    Pose got;
    double rms;
    if (!solve(r, prior, got, rms)) continue;
    double dfx = (got.x - prior.x) * SNAP_GAIN, dfy = (got.y - prior.y) * SNAP_GAIN;   // heading is left to the IMU
    if (std::hypot(dfx, dfy) * 2 > SNAP_MAX_IN) continue;
    chassis.odom_xyt_set(x + dfx * std::cos(h0) - dfy * std::sin(h0), y + dfx * std::sin(h0) + dfy * std::cos(h0), t);
    if (!recorder::recording()) std::printf("SNAP,%lu,%.2f,%.2f\n", static_cast<unsigned long>(now), dfx * 2, dfy * 2);   // the whole correction the readings asked for
  }
}

// FIX: the generated code calls this at the stops that are near a wall. nobody is standing there, so the sensors are read (median of 5; only readings under
// 20 in count, the walls first and then the pins / cups on them) and the odom is moved toward them by a KALMAN GAIN: how much the odom is doubted (it grows with the
// distance driven since the last fix, FIX_DRIFT per inch) against how much one reading is (FIX_SENSOR_IN). a young odom barely moves, an old one follows the walls.
// position only (the IMU keeps the heading). tools/sim_walls.py: neutral at 1% odom drift, better at 3% and up. every fix prints FIX,<ms>,<dx>,<dy> (inches, field frame).
constexpr double FIX_MAX_IN = 4, FIX_SENSOR_IN = 0.8, FIX_BASE_IN = 0.3, FIX_DRIFT = 0.015;
static bool origin_ok = false;
static double fix_x = 0, fix_y = 0;   // where the odom was at the last fix (or the start)

bool fix() {
  if (!installed() || !origin_ok) return false;
  double x = chassis.odom_x_get(), y = chassis.odom_y_get(), t = chassis.odom_theta_get();
  double h0 = snap_origin.h * PI / 180;
  Pose prior = {snap_origin.x + x * std::cos(h0) + y * std::sin(h0), snap_origin.y - x * std::sin(h0) + y * std::cos(h0), snap_origin.h + t};
  double r[ALIGN_N];
  read_all(r, 5);
  bool any = false;
  for (int i = 0; i < ALIGN_N; i++) {
    if (std::fabs(std::remainder(prior.h + ALIGN_SENSORS[i].deg, 90.0)) > SNAP_MAX_OFF_DEG) r[i] = -1;   // not square to a wall: reads garbage
    any = any || (r[i] > 0 && r[i] < MAX_USE_IN);
  }
  Pose got;
  double rms;
  if (!any || !solve_start(r, prior, got, rms)) {
    std::printf("FIX,%lu,none\n", static_cast<unsigned long>(pros::millis()));
    recorder::event("fix", 0, 0, 0);
    return false;
  }
  double dfx = got.x - prior.x, dfy = got.y - prior.y;
  if (std::hypot(dfx, dfy) > FIX_MAX_IN) {
    std::printf("FIX,%lu,rejected,%.2f,%.2f\n", static_cast<unsigned long>(pros::millis()), dfx, dfy);   // more likely a goal or a robot in front of the wall than the odom being that far off
    recorder::event("fixrej", dfx, dfy, 0);
    return false;
  }
  double since = std::hypot(x - fix_x, y - fix_y);
  double so = FIX_BASE_IN * FIX_BASE_IN + FIX_DRIFT * FIX_DRIFT * since * since;
  double g = so / (so + FIX_SENSOR_IN * FIX_SENSOR_IN);
  chassis.odom_xyt_set(x + g * (dfx * std::cos(h0) - dfy * std::sin(h0)), y + g * (dfx * std::sin(h0) + dfy * std::cos(h0)), t);
  fix_x = chassis.odom_x_get();
  fix_y = chassis.odom_y_get();
  std::printf("FIX,%lu,%.2f,%.2f,gain %.2f\n", static_cast<unsigned long>(pros::millis()), dfx, dfy, g);
  recorder::event("fix", dfx, dfy, g);   // wanted correction x, y (field in), gain applied
  return true;
}

// first line of a generated auton: sets the odom, then starts logging the run (the replay log, see recorder.cpp)
void start() {
  track_on = false;
  set_start_pose();
  origin_ok = std::isfinite(expected.x) && std::isfinite(expected.y) && std::isfinite(expected.h);
  if (origin_ok) snap_origin = expected;
  fix_x = chassis.odom_x_get();
  fix_y = chassis.odom_y_get();
  if (std::isfinite(expected.x) && std::isfinite(expected.y) && std::isfinite(expected.h)) snap_begin(expected);
  recorder::replay_begin();
}

// KALMAN TRACKING: field x, y from the odom plus the wall sensors, all the time (the IMU owns the heading). The odom moves the estimate and its
// uncertainty grows with the distance driven; every couple of inches each sensor that looks roughly square at bare wall is one measurement,
// weighted by its distance and thrown out if it is far off what the estimate predicts (a goal, a pin or a robot in the way).
constexpr double TRK_VAR_PER_IN = 0.003;  // in^2 of doubt per inch driven (0.5 in after 100 in). bigger = trusts the sensors more
constexpr double TRK_MAX_IN = 40;         // farther readings are too coarse to help
constexpr double TRK_STEP_IN = 2;         // drive this far between measurements: a sensor's error repeats when it looks at the same spot
constexpr double TRK_MAX_IPS = 40, TRK_GATE = 9;   // no updates faster than this (the sensors lag); gate = 3 standard deviations, squared

void track(bool on) { track_on = on; }

static void track_task() {
  bool running = false;
  double px = 0, py = 0, pt = 0, lx = 0, ly = 0, P00 = 0, P01 = 0, P11 = 0, sumx = 0, sumy = 0;
  std::uint32_t logged = 0;
  while (true) {
    pros::delay(50);
    if (!track_on || !origin_ok || !installed()) {
      running = false;
      continue;
    }
    double x = chassis.odom_x_get(), y = chassis.odom_y_get(), t = chassis.odom_theta_get();
    if (!running) {
      running = true;
      px = lx = x, py = ly = y, pt = t;
      P00 = P11 = 0.25, P01 = 0, sumx = sumy = 0;
      continue;
    }
    double moved = std::hypot(x - px, y - py), turned = std::fabs(t - pt);
    double mx = (x + px) / 2, my = (y + py) / 2, mt = (t + pt) / 2;   // a reading is about 25 ms old
    px = x, py = y, pt = t;
    P00 += TRK_VAR_PER_IN * moved;
    P11 += TRK_VAR_PER_IN * moved;
    if (moved > TRK_MAX_IPS * 0.05 || turned > 4 || std::hypot(x - lx, y - ly) < TRK_STEP_IN) continue;
    lx = x, ly = y;
    double h0 = snap_origin.h * PI / 180, c0 = std::cos(h0), s0 = std::sin(h0);
    Pose f = {snap_origin.x + mx * c0 + my * s0, snap_origin.y - mx * s0 + my * c0, snap_origin.h + mt};
    double dfx = 0, dfy = 0;
    for (int i = 0; i < ALIGN_N; i++) {
      int mm = raw_mm(i);
      double z = mm / 25.4, dir = f.h + ALIGN_SENSORS[i].deg;
      if (mm < 0 || z > TRK_MAX_IN || std::fabs(std::remainder(dir, 90.0)) > SNAP_MAX_OFF_DEG) continue;
      const AlignSensor& s = ALIGN_SENSORS[i];
      double h = f.h * PI / 180, sx = f.x + s.x * std::cos(h) + s.y * std::sin(h), sy = f.y - s.x * std::sin(h) + s.y * std::cos(h);
      double wall = predict(i, f);
      // anything standing on that wall in the way, at either height the lens could be at (ALIGN_SENSORS z vs the CAD): skip
      if (cast(sx, sy, dir, true, s.z) < wall - 0.1 || cast(sx, sy, dir, true, s.z - 1.24) < wall - 0.1) continue;
      double Hx = (predict(i, {f.x + 0.01, f.y, f.h}) - wall) / 0.01, Hy = (predict(i, {f.x, f.y + 0.01, f.h}) - wall) / 0.01;
      double sd = 0.6 + 0.04 * std::fmax(0.0, z - 8);   // +-15 mm close, about 5% far
      double PHx = P00 * Hx + P01 * Hy, PHy = P01 * Hx + P11 * Hy, S = Hx * PHx + Hy * PHy + sd * sd, e = z - wall;
      if (e * e > TRK_GATE * S) continue;
      double Kx = PHx / S, Ky = PHy / S;
      f.x += Kx * e, f.y += Ky * e;
      dfx += Kx * e, dfy += Ky * e;
      P00 -= Kx * PHx, P01 -= Kx * PHy, P11 -= Ky * PHy;
    }
    if (dfx == 0 && dfy == 0) continue;
    double ox = dfx * c0 - dfy * s0, oy = dfx * s0 + dfy * c0;
    chassis.odom_x_set(chassis.odom_x_get() + ox);
    chassis.odom_y_set(chassis.odom_y_get() + oy);
    px += ox, py += oy, lx += ox, ly += oy;
    sumx += dfx, sumy += dfy;
    if (pros::millis() - logged > 500) {
      logged = pros::millis();
      std::printf("TRK,%lu,total %.2f,%.2f,sd %.2f\n", static_cast<unsigned long>(logged), sumx, sumy, std::sqrt(P00 + P11));
      recorder::event("trk", sumx, sumy, std::sqrt(P00 + P11));
    }
  }
}

void line(char* buf, std::size_t n) {
  double r[ALIGN_N], ox, oy, oh, rms;
  read_all(r, 1);
  Pose f = {0, 0, 0};
  if (!error(r, ox, oy, oh, rms, &f)) {
    std::snprintf(buf, n, "ALIGN %s  mm %d %d %d        ", std::isfinite(expected.x) ? "no good reading" : "no start pose", raw_mm(0), raw_mm(1), raw_mm(2));
    return;
  }
  // where the sensors say the robot is, on the field (x right, y up, heading 0 = up the map): you look at it and say whether that is about right
  std::snprintf(buf, n, "SEES x %.1f y %.1f h %.0f  off %.1f in%s        ", f.x, f.y, std::fmod(f.h + 360, 360), std::hypot(ox, oy),
                std::hypot(ox, oy) < OK_IN && std::fabs(oh) < OK_DEG ? " OK" : "");
}

}  // namespace align

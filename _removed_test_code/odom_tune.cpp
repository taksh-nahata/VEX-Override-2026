#include "main.h"
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

// TUNE ODOM: drives a curved waypoint path and a move that ends at a heading, over and over with different path-following settings,
// scores each one (time, how far it strayed from the path, how far from the goal it ended) and keeps the best. About 2-3 minutes.
// Needs 4 ft ahead and 3 ft to the right of the robot. Press B on the controller at any time to stop. Use a charged battery.
// Tune the drive, turn and heading PID first.

namespace {

template <typename... A>
void row(int line, const char* fmt, A... a) {
  pros::screen::print(TEXT_MEDIUM, line, fmt, a...);
}

bool aborted = false;
bool auto_return = true;   // false in ODOM LIVE: the robot just stops where it ends, you put it back on the mark

struct Pose { double x, y, t; };

double wrap(double a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

Pose pose() { return {chassis.odom_x_get(), chassis.odom_y_get(), chassis.odom_theta_get()}; }

struct Trace {
  std::vector<Pose> p;
  double secs = 0;
  bool timed_out = false;
};

// follows a move that has just been started: records where the robot is every 10 ms until the move ends or the time runs out
Trace follow(int limit_ms) {
  Trace tr;
  std::uint32_t t0 = pros::millis();
  while (chassis.drive_mode_get() != ez::DISABLE && pros::millis() - t0 < (std::uint32_t)limit_ms) {
    tr.p.push_back(pose());
    pros::delay(10);
  }
  tr.timed_out = chassis.drive_mode_get() != ez::DISABLE;
  tr.secs = (pros::millis() - t0) / 1000.0;
  if (tr.timed_out) chassis.drive_mode_set(ez::DISABLE);
  pros::delay(200);   // let it roll to a stop
  tr.p.push_back(pose());
  return tr;
}

// the path the waypoint test is supposed to follow: start, then the three waypoints
const std::vector<std::pair<double, double>> PATH = {{0, 0}, {0, 10}, {12, 26}, {24, 36}};

double dist_to_segment(double px, double py, double ax, double ay, double bx, double by) {
  double dx = bx - ax, dy = by - ay, len2 = dx * dx + dy * dy;
  double u = len2 > 0 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / len2, 0.0, 1.0) : 0;
  return std::hypot(px - (ax + u * dx), py - (ay + u * dy));
}

// the farthest the robot got from the path
double cross_track(const std::vector<Pose>& p) {
  double worst = 0;
  for (const Pose& q : p) {
    double best = 1e9;
    for (size_t i = 0; i + 1 < PATH.size(); i++)
      best = std::min(best, dist_to_segment(q.x, q.y, PATH[i].first, PATH[i].second, PATH[i + 1].first, PATH[i + 1].second));
    worst = std::max(worst, best);
  }
  return worst;
}

// back to the start, facing the way it began, so the next try starts from the same place. returns how far odom says it is from
// the start (before it is told that this is 0, 0)
double go_home() {
  chassis.pid_odom_set({{0_in, 0_in}, ez::rev, 90}, true);
  follow(4500);
  chassis.pid_turn_set(0_deg, 90);
  follow(2500);
  Pose h = pose();
  chassis.odom_xy_set(0.0, 0.0);   // position only: changing the heading here makes the odom library invent a move
  return std::hypot(h.x, h.y);
}

struct Score {
  double cost = 1e9, secs = 0, stray = 0, err = 0, herr = 0, home = 0, ex = 0, ey = 0, et = 0;   // ex, ey, et: where odom says it ended
  bool valid() const { return cost < 1e8; }
};

// curved path through three waypoints (the kind the autons use). ends at 24, 36
Score path_trial() {
  chassis.odom_xy_set(0.0, 0.0);   // position only: changing the heading here makes the odom library invent a move
  chassis.pid_odom_set({{{0_in, 10_in}, ez::fwd, 90}, {{12_in, 26_in}, ez::fwd, 80}, {{24_in, 36_in}, ez::fwd, 60}}, true);
  Trace tr = follow(4500);
  Pose e = tr.p.back();
  Score s;
  s.secs = tr.secs;
  s.ex = e.x; s.ey = e.y; s.et = e.t;
  s.stray = cross_track(tr.p);
  s.err = std::hypot(e.x - 24, e.y - 36);
  s.cost = s.secs + 0.3 * s.stray + 1.0 * s.err + (tr.timed_out ? 5 : 0);
  s.home = auto_return ? go_home() : 0;
  return s;
}

// one move that has to end at 20, 20 facing `goal` degrees (90 is right)
Score boomerang_trial(double goal = 90) {
  chassis.odom_xy_set(0.0, 0.0);   // position only: changing the heading here makes the odom library invent a move
  chassis.pid_odom_set({{20_in, 20_in, goal * 1_deg}, ez::fwd, 90}, true);
  Trace tr = follow(4500);
  Pose e = tr.p.back();
  Score s;
  s.secs = tr.secs;
  s.ex = e.x; s.ey = e.y; s.et = e.t;
  s.err = std::hypot(e.x - 20, e.y - 20);
  s.herr = std::fabs(wrap(e.t - goal));
  s.cost = s.secs + 1.0 * s.err + 0.1 * s.herr + (tr.timed_out ? 5 : 0);
  s.home = auto_return ? go_home() : 0;
  return s;
}

// the same move done with auton::go_to_facing
Score facing_trial(double goal) {
  chassis.odom_xy_set(0.0, 0.0);   // position only: changing the heading here makes the odom library invent a move
  std::uint32_t t0 = pros::millis();
  auton::go_to_facing(20, 20, goal, 90);
  Score s;
  s.secs = (pros::millis() - t0) / 1000.0;
  pros::delay(200);
  Pose e = pose();
  s.ex = e.x; s.ey = e.y; s.et = e.t;
  s.err = std::hypot(e.x - 20, e.y - 20);
  s.herr = std::fabs(wrap(e.t - goal));
  s.cost = s.secs + s.err + 0.1 * s.herr;
  return s;
}

// the paths assume the robot starts facing the way it did when it was powered on (heading 0)
bool aligned() { return std::fabs(wrap(chassis.odom_theta_get())) < 3.0; }

int n = 0, total = 19;

template <typename F>
Score attempt(const char* stage, const char* what, F trial) {
  if (aborted) return Score();
  if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) { aborted = true; return Score(); }
  n++;
  pros::screen::erase();
  row(0, "TUNE ODOM: %s  %d/%d", stage, n, total);
  row(2, "trying %s", what);
  row(8, "B on the controller = stop");
  Score s = trial();
  pros::delay(200);
  return s;
}

}  // namespace

void tune_odom() {
  aborted = false;
  auto_return = true;
  n = 0;
  double battery = pros::battery::get_capacity();
  pros::screen::erase();
  row(0, "TUNE ODOM");
  row(2, "Clear 4 ft ahead and 3 ft to the right.");
  row(3, "About 3 minutes. Battery %.0f%%.", battery);
  if (battery < 40) {
    row(5, "Battery too low. Swap it, then run this again.");
    row(7, "A = back");
    while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
    pros::screen::erase();
    return;
  }
  row(5, "A = start     B = stop at any time");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);

  // 1. how hard it steers toward the path
  Score best_path;
  double best_kp = 6.5, best_kd = 52.5;
  for (double kp : {3.0, 4.5, 6.5}) {
    for (double ratio : {5.0, 8.0}) {
      char what[40];
      snprintf(what, sizeof(what), "steering kP %.1f kD %.1f", kp, kp * ratio);
      chassis.pid_odom_angular_constants_set(kp, 0.0, kp * ratio);
      Score s = attempt("STEERING", what, path_trial);
      if (s.cost < best_path.cost) { best_path = s; best_kp = kp; best_kd = kp * ratio; }
    }
  }
  chassis.pid_odom_angular_constants_set(best_kp, 0.0, best_kd);

  // 2. how far ahead on the path it aims
  double best_look = 7;
  for (double look : {5.0, 7.0, 9.0, 12.0}) {
    char what[40];
    snprintf(what, sizeof(what), "look-ahead %.0f in", look);
    chassis.odom_look_ahead_set(look);
    Score s = attempt("LOOK-AHEAD", what, path_trial);
    if (s.cost < best_path.cost) { best_path = s; best_look = look; }
  }
  chassis.odom_look_ahead_set(best_look);

  // 3. moves that end at a heading
  Score best_boom;
  double best_dist = 16, best_lead = 0.625;
  for (double dist : {10.0, 16.0, 22.0}) {
    for (double lead : {0.4, 0.65, 0.9}) {
      char what[40];
      snprintf(what, sizeof(what), "boomerang %.0f in, lead %.2f", dist, lead);
      chassis.odom_boomerang_distance_set(dist);
      chassis.odom_boomerang_dlead_set(lead);
      Score s = attempt("HEADING MOVE", what, [] { return boomerang_trial(90); });
      if (s.cost < best_boom.cost) { best_boom = s; best_dist = dist; best_lead = lead; }
    }
  }
  chassis.odom_boomerang_distance_set(best_dist);
  chassis.odom_boomerang_dlead_set(best_lead);

  // last check with the winners: how far odom thinks it is from the start after a path out and back
  Score check;
  double real = 0;
  if (!aborted) {
    pros::screen::erase();
    row(2, "final check...");
    check = path_trial();
    pros::screen::erase();
    real = 0;
    while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {   // measure how far it really is from the start mark
      row(0, "HOW FAR FROM THE START MARK?");
      row(2, "Measure from where the robot started to where");
      row(3, "it is now. (Odom thinks %.2f in.)", check.home);
      row(5, "Now: %.2f in        ", real);
      row(7, "UP / DOWN = +- 0.25 in      A = ok");
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) real += 0.25;
      if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) real = std::max(0.0, real - 0.25);
      pros::delay(20);
    }
  }

  pros::screen::erase();
  row(0, "ODOM RESULTS   (photo this)%s", aborted ? "  STOPPED" : "");
  row(1, "steering kP %.2f kD %.1f  look %.0f in", best_kp, best_kd, best_look);
  row(2, "  path: %.2fs stray %.2f end err %.2f", best_path.secs, best_path.stray, best_path.err);
  row(3, "boomerang dist %.0f  lead %.2f", best_dist, best_lead);
  row(4, "  %.2fs end err %.2f in, heading err %.1f", best_boom.secs, best_boom.err, best_boom.herr);
  row(6, "out and back: odom home err %.2f in", check.home);
  row(7, "  real distance from start mark %.2f in", real);
  row(9, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// TUNE ODOM LIVE: you pick a setting on the controller, change it, and run the test again. Nothing to re-upload between tries.
// The odom library uses the DRIVE PID numbers (xy kP / kD) to control how fast the robot closes in on a point, so they are here too.
void tune_odom_live() {
  auto_return = false;   // no automatic trip back: put the robot back on the start mark yourself
  // look-ahead, boomerang distance, boomerang lead, boomerang kP, boomerang kD, xy kP, xy kD
  double v[7] = {7, 16, 0.625, 5.8, 32.5, 35.0, 302.6};
  const double step[7] = {1, 2, 0.05, 0.5, 5, 5, 20};
  const char* names[7] = {"look-ahead (in)", "boomerang dist ", "boomerang lead ", "boomerang kP   ", "boomerang kD   ", "xy kP (drive)  ", "xy kD (drive)  "};
  int sel = 0;
  Score boom, face;
  bool have_boom = false, have_face = false;
  auto apply = [&] {
    chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);   // steering while following a path: tuned, leave it
    chassis.odom_look_ahead_set(v[0]);
    chassis.odom_boomerang_distance_set(v[1]);
    chassis.odom_boomerang_dlead_set(v[2]);
    chassis.pid_odom_boomerang_constants_set(v[3], 0.0, v[4]);
    chassis.pid_drive_constants_set(v[5], 0.0, v[6]);
  };
  apply();
  chassis.odom_xy_set(0.0, 0.0);   // position only: changing the heading here makes the odom library invent a move
  pros::screen::erase();
  while (true) {
    if (aligned()) row(0, "ODOM LIVE  X head  Y facing  B done   heading %.1f ok     ", wrap(chassis.odom_theta_get()));
    else row(0, "TURN THE ROBOT FORWARD first: heading %.1f (needs 0 +-3)   ", wrap(chassis.odom_theta_get()));
    for (int i = 0; i < 7; i++) row(1 + i, "%c %s %.2f   ", i == sel ? '>' : ' ', names[i], v[i]);
    if (have_boom) row(9, "X: err %.1f herr %.1f end %.0f %.0f %.0fdeg  ", boom.err, boom.herr, boom.ex, boom.ey, boom.et);
    if (have_face) row(10, "Y: %.1fs err %.1f herr %.1f end %.0f %.0f %.0fdeg  ", face.secs, face.err, face.herr, face.ex, face.ey, face.et);
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) break;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) sel = (sel + 1) % 7;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) sel = (sel + 6) % 7;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) { v[sel] += step[sel]; apply(); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) { v[sel] = std::max(0.0, v[sel] - step[sel]); apply(); }
    // each button is read once per loop: reading a press twice loses it
    bool run_x = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X);
    bool run_y = master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y);
    if ((run_x || run_y) && !aligned()) {
      // not facing forward: the top line says so, and nothing runs
    } else if (run_x) {
      pros::screen::erase(); row(2, "running the heading move..."); boom = boomerang_trial(90); have_boom = true; pros::screen::erase();
    } else if (run_y) {
      pros::screen::erase(); row(2, "running the facing move..."); face = facing_trial(90); have_face = true; pros::screen::erase();
    }
    pros::delay(20);
  }
  pros::screen::erase();
  row(0, "YOUR ODOM NUMBERS   (photo this)");
  for (int i = 0; i < 7; i++) row(2 + i, "%s %.2f", names[i], v[i]);
  row(10, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

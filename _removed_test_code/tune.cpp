#include "main.h"
#include <algorithm>
#include <cmath>
#include <vector>

// AUTO TUNE PID: runs the drive, turn and heading PID through short test moves by itself, scores each try (how fast it settles,
// how far it overshoots, how far off it ends) and keeps the best constants. About 2 minutes. Ends with a results screen to photograph.
// Needs 3 ft clear ahead of the robot and 1 ft behind it. Press B on the controller at any time to stop. Use a charged battery.
//
// Every test move is watched for a fixed time instead of waiting for the PID to say it's done, so one bad try can't hang the run.

namespace {

template <typename... A>
void row(int line, const char* fmt, A... a) {
  pros::screen::print(TEXT_MEDIUM, line, fmt, a...);
}

bool aborted = false;
double turn_ki = 0.05;   // the turn tuner tries more than one

double drive_pos() { return (chassis.drive_sensor_left() + chassis.drive_sensor_right()) / 2; }

struct Score {
  double kp = 0, kd = 0, ratio = 0, cost = 1e9, over = 0, err = 0, settle = 0;
  bool valid() const { return cost < 1e8; }
};

// watches `value` for ms, then stops the drive and waits a moment for it to coast to a stop
template <typename F>
std::vector<double> watch(F value, int ms) {
  std::vector<double> v;
  std::uint32_t t0 = pros::millis();
  while (pros::millis() - t0 < (std::uint32_t)ms) {
    v.push_back(value());
    pros::delay(10);
  }
  chassis.drive_mode_set(ez::DISABLE);
  pros::delay(150);
  v.push_back(value());
  return v;
}

// how one move went. `target` is where it should end (always positive here), `tol` is what counts as settled
struct Move { double over, err, settle_s; };

Move judge(const std::vector<double>& v, double target, double tol) {
  Move m{0, 0, 0};
  int last_out = -1;
  for (size_t i = 0; i < v.size(); i++) {
    m.over = std::max(m.over, v[i] - target);
    if (std::fabs(v[i] - target) > tol) last_out = (int)i;
  }
  m.err = std::fabs(v.back() - target);
  m.settle_s = (last_out + 1) * 0.01;   // never settled = the whole window
  return m;
}

Score finish(double kp, double kd, const Move& a, const Move& b, double over_w, double err_w) {
  Score s;
  s.kp = kp; s.kd = kd; s.ratio = kd / kp;
  s.over = std::max(a.over, b.over);
  s.err = std::max(a.err, b.err);
  s.settle = std::max(a.settle_s, b.settle_s);
  s.cost = (a.settle_s + b.settle_s) / 2 + over_w * (a.over + b.over) / 2 + err_w * (a.err + b.err) / 2;
  return s;
}

// out and back 18 in
Score drive_trial(double kp, double kd) {
  chassis.pid_drive_constants_set(kp, 0.0, kd);
  chassis.pid_targets_reset();
  chassis.pid_drive_set(18.0, 90, true);
  pros::delay(30);
  double p0 = drive_pos();
  auto out = watch([&] { return drive_pos() - p0; }, 1600);
  double went = drive_pos() - p0;   // come back exactly as far as it really went, so the robot doesn't creep away over many tries
  if (went < 2) return Score();
  chassis.pid_drive_set(-went, 90, true);
  pros::delay(30);
  p0 = drive_pos();
  auto back = watch([&] { return p0 - drive_pos(); }, 1600);
  return finish(kp, kd, judge(out, 18, 0.75), judge(back, went, 0.75), 1.0, 2.0);
}

// 90 degrees and back. the imu is told it is at 0 (or 90) before each move, so the turn is measured from where the robot really is
Score turn_trial(double kp, double kd) {
  chassis.pid_turn_constants_set(kp, turn_ki, kd, 15.0);
  chassis.pid_targets_reset();
  chassis.drive_angle_set(0.0);
  chassis.pid_turn_set(90.0, 90);
  auto out = watch([&] { return chassis.drive_imu_get(); }, 1700);
  double here = chassis.drive_imu_get();
  chassis.drive_angle_set(here);   // keep the real position, only make the turn target start from it
  chassis.pid_turn_set(here - 90.0, 90);
  auto back = watch([&] { return here - chassis.drive_imu_get(); }, 1700);
  return finish(kp, kd, judge(out, 90, 1.5), judge(back, 90, 1.5), 0.4, 0.8);
}

// while it drives, the imu is told it is 10 degrees off, so the heading PID has to steer the robot 10 degrees to fix it
Score heading_trial(double kp, double kd) {
  chassis.pid_heading_constants_set(kp, 0.0, kd);
  chassis.pid_targets_reset();
  chassis.pid_drive_set(18.0, 70, true);
  pros::delay(30);
  double p_start = drive_pos();
  double real = chassis.drive_imu_get(), fake = real - 10.0;
  chassis.drive_imu_reset(fake);
  auto v = watch([&] { return chassis.drive_imu_get() - fake; }, 1500);
  double turned = chassis.drive_imu_get() - fake;   // put the robot back where it started: undo the turn, then the exact distance
  double went = drive_pos() - p_start;
  chassis.pid_turn_relative_set(-turned, 90);
  watch([] { return 0.0; }, 1200);
  if (std::fabs(went) > 0.5) {
    chassis.pid_drive_set(-went, 90, true);
    watch([] { return 0.0; }, 1600);
  }
  if (std::fabs(turned) > 40) return Score();   // it spun instead of steering: not a real result
  double lo = *std::min_element(v.begin(), v.end()), hi = *std::max_element(v.begin(), v.end());
  if (hi - lo < 3) return Score();   // it never steered: not a real result
  Move m = judge(v, 10, 1.5);
  return finish(kp, kd, m, m, 0.4, 0.8);
}

// every kp with every kd/kp ratio, then 4 more tries around the best one
Score search(const char* name, std::vector<double> kps, std::vector<double> ratios, Score (*trial)(double, double)) {
  Score best;
  int n = 0, total = (int)(kps.size() * ratios.size()) + 4;
  auto run = [&](double kp, double ratio) {
    if (aborted) return;
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_B)) { aborted = true; return; }
    n++;
    pros::screen::erase();
    row(0, "AUTO TUNE: %s  %d/%d", name, n, total);
    row(2, "trying kP %.2f  kD %.1f", kp, kp * ratio);
    if (best.valid()) row(4, "best so far kP %.2f kD %.1f", best.kp, best.kd);
    if (best.valid()) row(5, "cost %.2f", best.cost);
    row(8, "B on the controller = stop");
    Score s = trial(kp, kp * ratio);
    if (s.cost < best.cost) best = s;
    pros::delay(200);
  };
  for (double kp : kps)
    for (double r : ratios) run(kp, r);
  if (!best.valid()) return best;
  Score coarse = best;
  for (double fp : {0.8, 1.25})
    for (double fr : {0.75, 1.33}) run(coarse.kp * fp, coarse.ratio * fr);
  return best;
}

void show_score(int line, const char* name, const Score& s) {
  if (s.valid()) {
    row(line, "%-7s kP %.2f kD %.1f", name, s.kp, s.kd);
    row(line + 1, "  cost %.2f ovr %.2f err %.2f t %.2fs", s.cost, s.over, s.err, s.settle);
  } else {
    row(line, "%-7s kept the old numbers", name);
  }
}

}  // namespace

void tune_pid() {
  aborted = false;
  double battery = pros::battery::get_capacity();
  pros::screen::erase();
  row(0, "AUTO TUNE PID");
  row(2, "Clear 3 ft ahead and 1 ft behind the robot.");
  row(3, "About 2 minutes. Battery %.0f%%.", battery);
  if (battery < 40) {
    row(5, "Battery too low. Swap it, then run this again.");
    row(7, "A = back");
    while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
    pros::screen::erase();
    return;
  }
  row(5, "A = start     B = stop at any time");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);

  Score d = search("DRIVE", {14, 20, 28}, {4.0, 6.5}, drive_trial);
  if (d.valid()) chassis.pid_drive_constants_set(d.kp, 0.0, d.kd);
  Score t = aborted ? Score() : search("TURN", {2.4, 3.2, 4.2}, {5.0, 8.0}, turn_trial);
  if (t.valid()) chassis.pid_turn_constants_set(t.kp, 0.05, t.kd, 15.0);
  Score h = aborted ? Score() : search("HEADING", {8, 12, 16}, {1.2, 2.4}, heading_trial);
  if (h.valid()) chassis.pid_heading_constants_set(h.kp, 0.0, h.kd);

  // last check with the winners: 36 in out and back, shows what the odom wheels say too
  double v_end = 0, h_end = 0, drive_end = 0;
  if (!aborted) {
    pros::screen::erase();
    row(2, "final check: 36 in");
    chassis.pid_targets_reset();
    horizontal_tracker.reset();
    vertical_tracker.reset();
    chassis.pid_drive_set(36.0, 90, true);
    pros::delay(30);
    double p0 = drive_pos();
    watch([] { return 0.0; }, 2400);
    v_end = vertical_tracker.get();
    h_end = horizontal_tracker.get();
    drive_end = drive_pos() - p0;
    chassis.pid_drive_set(-36.0, 90, true);
    watch([] { return 0.0; }, 2400);
  }

  pros::screen::erase();
  row(0, "TUNE RESULTS   (photo this)%s", aborted ? "  STOPPED" : "");
  show_score(1, "drive", d);
  show_score(3, "turn", t);
  show_score(5, "heading", h);
  row(8, "36in: drive %.2f  V %.2f  H %.2f", drive_end, v_end, h_end);
  row(9, "code: dirV %d dirH %d", DIR_ODOM_VERTICAL, DIR_ODOM_HORIZONTAL);
  row(10, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// just the turn PID, with a stronger integral tried as well. about a minute
void tune_turn() {
  aborted = false;
  double battery = pros::battery::get_capacity();
  pros::screen::erase();
  row(0, "TUNE TURN");
  row(2, "The robot turns 90 degrees back and forth in place.");
  row(3, "About 1 minute. Battery %.0f%%.", battery);
  if (battery < 40) {
    row(5, "Battery too low. Swap it, then run this again.");
    row(7, "A = back");
    while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
    pros::screen::erase();
    return;
  }
  row(5, "A = start     B = stop at any time");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);

  Score best;
  double best_ki = 0.05;
  for (double ki : {0.05, 0.12}) {
    if (aborted) break;
    turn_ki = ki;
    Score s = search(ki < 0.1 ? "TURN ki 0.05" : "TURN ki 0.12", {4.2, 5.6, 7.2}, {8.0, 11.0}, turn_trial);
    if (s.cost < best.cost) { best = s; best_ki = ki; }
  }
  if (best.valid()) chassis.pid_turn_constants_set(best.kp, best_ki, best.kd, 15.0);

  pros::screen::erase();
  row(0, "TURN RESULTS   (photo this)%s", aborted ? "  STOPPED" : "");
  if (best.valid()) {
    row(2, "kP %.2f  kD %.1f  kI %.2f", best.kp, best.kd, best_ki);
    row(3, "cost %.2f  over %.2f  end err %.2f  t %.2fs", best.cost, best.over, best.err, best.settle);
  } else {
    row(2, "nothing worked: kept the old numbers");
  }
  row(6, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

#include "main.h"
#include <algorithm>
#include <cmath>

// One guided program that measures everything at once. The brain screen says what to do at each step, A goes to the next step,
// and it ends with 2 result pages to take a photo of. Run it from the auton list ("CALIBRATE ALL").

namespace {

constexpr double PI = 3.14159265358979;

template <typename... A>
void row(int line, const char* fmt, A... a) {
  pros::screen::print(TEXT_MEDIUM, line, fmt, a...);
}

// shows a step and waits. A = go (returns true). B = skip (returns false, only if can_skip)
bool step(const char* title, const char* l1, const char* l2, bool can_skip = false) {
  pros::screen::erase();
  row(0, "%s", title);
  row(2, "%s", l1);
  row(3, "%s", l2);
  row(5, can_skip ? "A = go      B = skip" : "A = go");
  while (true) {
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) return true;
    if (can_skip && master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) return false;
    pros::delay(20);
  }
}

void busy(const char* text) {
  pros::screen::erase();
  row(2, "%s", text);
}

// one second of imu readings averaged
void tilt(double& roll, double& pitch) {
  busy("measuring... hold still");
  double r = 0, p = 0;
  int n = 0;
  for (int i = 0; i < 50; i++) {
    double a = chassis.imu.get_roll(), b = chassis.imu.get_pitch();
    if (std::isfinite(a) && std::isfinite(b)) { r += a; p += b; n++; }
    pros::delay(20);
  }
  roll = n ? r / n : 0;
  pitch = n ? p / n : 0;
}

}  // namespace

void calibrate_all() {
  double roll0, pitch0, roll1, pitch1;
  double fwd_real = 48, push_h, push_v;
  int claw_free = 0, claw_grip = 0;
  bool claw_released = false;
  double hue[3][2] = {};
  int prox[3][2] = {};
  bool got[3] = {false, false, false};

  step("CALIBRATE ALL", "Robot on a flat floor with 5 ft clear", "all around it. Press A at each step.");

  step("1/8  IMU FLAT", "Set the robot flat and still.", "Don't touch it until it says done.");
  tilt(roll0, pitch0);

  step("2/8  IMU NOSE UP", "Tip the FRONT up about 15 degrees", "and hold it still.");
  tilt(roll1, pitch1);

  step("3/8  SPIN TEST", "The robot spins 8 times in place.", "Keep clear of it.");
  busy("spinning...");
  cal_spin();

  step("4/8  FORWARD TEST", "Put tape where the front is. It drives", "forward 48 in. Keep 5 ft clear.");
  busy("driving...");
  cal_forward();
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {   // type in how far it really went
    row(0, "5/8  HOW FAR DID IT GO?");
    row(2, "Measure from the tape.");
    row(3, "Now: %.2f in        ", fwd_real);
    row(5, "UP / DOWN = +- 0.25 in      A = ok");
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) fwd_real += 0.25;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) fwd_real -= 0.25;
    pros::delay(20);
  }

  horizontal_tracker.reset();
  vertical_tracker.reset();
  step("6/8  PUSH RIGHT", "Push the robot straight RIGHT 24 in", "by hand (measure it), then press A.");
  push_h = horizontal_tracker.get();
  push_v = vertical_tracker.get();

  step("7/8  CLAW EMPTY", "Nothing in the claw. It closes for a", "second, then opens.");
  claw::close();
  pros::delay(900);
  claw_free = claw::peak_ma();
  claw::open();
  pros::delay(1300);

  step("7/8  CLAW GRIP", "Put a pin or cup in the claw.", "It closes on it, then opens.");
  claw::close();
  std::uint32_t t0 = pros::millis();
  while (!claw::gripped() && pros::millis() - t0 < 4000) pros::delay(10);
  pros::delay(300);
  claw_grip = claw::peak_ma();
  claw::open();
  pros::delay(1300);
  claw_released = !step("7/8  CLAW RELEASE", "Did the pin fall out and the claw", "stay open?  A = yes   B = no", true);

  const char* names[3] = {"RED", "BLUE", "YELLOW"};
  for (int c = 0; c < 3; c++) {
    char l1[40];
    snprintf(l1, sizeof(l1), "Put BOTH sensors on a %s toggle.", names[c]);
    if (step("8/8  TOGGLE COLORS", l1, "Close to it, like in the robot.", true)) {
      busy("reading...");
      toggles::sample(hue[c], prox[c]);
      got[c] = true;
    }
  }

  // result pages
  double SPIN_TO_OFFSET = 1.0 / (cal_spin_angle * PI / 180.0);   // the real angle it turned, not an assumed 8 turns
  pros::screen::erase();
  row(0, "RESULTS 1/2   (photo this)");
  row(1, "imu flat  roll %.1f pitch %.1f", roll0, pitch0);
  row(2, "imu up    roll %.1f pitch %.1f", roll1, pitch1);
  row(3, "spin raw  H %.2f  V %.2f  (%.2f turns)", cal_spin_h, cal_spin_v, cal_spin_angle / 360.0);
  row(4, "spin off  H %.3f  V %.3f", cal_spin_h * SPIN_TO_OFFSET, cal_spin_v * SPIN_TO_OFFSET);
  row(5, "fwd real %.2f  V %.2f  H %.2f", fwd_real, cal_fwd_v, cal_fwd_h);
  row(6, "fwd drive wheels %.2f", cal_fwd_drive);
  row(7, "push 24in  H %.2f  V %.2f", push_h, push_v);
  row(8, "code: dirV %d dirH %d", DIR_ODOM_VERTICAL, DIR_ODOM_HORIZONTAL);
  row(9, "A = next page");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);

  pros::screen::erase();
  row(0, "RESULTS 2/2   (photo this)");
  row(1, "claw empty %d mA  grip %d mA  %s", claw_free, claw_grip, claw_released ? "released ok" : "RELEASE BAD");
  for (int c = 0; c < 3; c++) {
    if (got[c]) row(3 + c, "%-6s L %.0f/%d   R %.0f/%d", names[c], hue[c][0], prox[c][0], hue[c][1], prox[c][1]);
    else row(3 + c, "%-6s skipped", names[c]);
  }
  row(7, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// just the sideways tracking wheel: does it read, which way, how big, how far from the center
void cal_horizontal() {
  step("CAL HORIZONTAL", "Robot on a flat floor with 5 ft clear.", "Two quick tests.");
  horizontal_tracker.reset();
  vertical_tracker.reset();
  step("1/2  PUSH RIGHT", "Push the robot straight RIGHT 24 in", "by hand (measure it), then press A.");
  double push = horizontal_tracker.get();

  step("2/2  SPIN TEST", "The robot spins 8 times in place.", "Keep clear of it.");
  busy("spinning...");
  cal_spin();

  double sign = push >= 0 ? 1 : -1;
  double off = cal_spin_h * sign / (cal_spin_angle * PI / 180.0);   // clockwise spin moves a wheel in FRONT of center to the right
  pros::screen::erase();
  row(0, "HORIZONTAL RESULTS   (photo this)");
  row(1, "push 24in raw  H %.2f   (V %.2f)", push, vertical_tracker.get());
  if (std::fabs(push) < 5) row(2, "H BARELY MOVED: sensor or port problem");
  else row(2, "direction: %s", push > 0 ? "ok (right is +)" : "FLIP dirH");
  row(3, "wheel diameter should be %.3f", ODOM_HORIZONTAL_WHEEL_DIAMETER * 24.0 / std::max(std::fabs(push), 0.01));
  row(4, "spin raw H %.2f  (%.2f turns)", cal_spin_h, cal_spin_angle / 360.0);
  row(5, "offset %.3f in, wheel is %s center", std::fabs(off), off >= 0 ? "IN FRONT of" : "BEHIND");
  row(7, "code: dirH %d diam %.3f offset %.3f", DIR_ODOM_HORIZONTAL, ODOM_HORIZONTAL_WHEEL_DIAMETER, ODOM_HORIZONTAL_OFFSET);
  row(9, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// finds how far the toggles must keep turning after they see the color. flip to a color (it stops the moment a sensor sees it),
// then hold UP to turn the toggles further until they are flipped all the way. the screen counts the degrees you turned
void toggle_test() {
  toggles::set_extra_deg(0);   // for this test it stops right when it sees the color
  double l0 = 0, r0 = 0, l = 0, r = 0, saved = -1;
  toggles::positions(l0, r0);
  while (true) {
    toggles::positions(l, r);
    double turned = std::max(l - l0, r - r0);
    row(0, "TOGGLE TEST");
    row(2, "A = flip to RED     X = flip to BLUE");
    row(3, "It stops when a sensor sees the color.");
    row(4, "Then HOLD UP to turn it on until the toggle");
    row(5, "is flipped all the way. DOWN turns it back.");
    row(7, "turned since it stopped:  L %.0f  R %.0f deg   ", l - l0, r - r0);
    row(8, "B = save %.0f deg and finish        ", std::max(turned, 0.0));
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) { saved = std::max(turned, 0.0); break; }
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) toggles::jog(6000);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) toggles::jog(-6000);
    else toggles::jog(0);
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) { toggles::go_to(toggles::RED); toggles::positions(l0, r0); }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) { toggles::go_to(toggles::BLUE); toggles::positions(l0, r0); }
    pros::delay(20);
  }
  toggles::jog(0);
  toggles::set_extra_deg(saved);
  pros::screen::erase();
  row(0, "TOGGLE TEST   (photo this)");
  row(2, "extra turn after seeing the color: %.0f deg", saved);
  row(4, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// Does odom think the robot moved when it only turned in place? It shouldn't. The odom library flips the sign of each pod's offset
// (that is what its "flip" setting is), so this turns the robot 90 degrees with each combination of the two pods' flip settings
// and reports how far odom thinks the robot moved. The right combination reads near 0.
static double turn_drift(bool flip_h, bool flip_v, double& angle) {
  horizontal_tracker.distance_to_center_flip_set(flip_h);
  vertical_tracker.distance_to_center_flip_set(flip_v);
  chassis.pid_targets_reset();
  chassis.odom_xy_set(0.0, 0.0);   // position only: setting the heading would make the odom library invent a move
  double a0 = chassis.drive_imu_get();
  chassis.pid_turn_relative_set(90.0, 100);
  chassis.pid_wait();
  pros::delay(600);
  angle = chassis.drive_imu_get() - a0;
  double drift = std::hypot(chassis.odom_x_get(), chassis.odom_y_get());
  chassis.pid_turn_relative_set(-90.0, 100);   // turn back so the next try starts the same way
  chassis.pid_wait();
  pros::delay(400);
  return drift;
}

void cal_offset_sign() {
  step("CHECK OFFSET SIGNS", "The robot turns 90 degrees in place 4 times", "(and back). Keep clear. It starts facing forward.");
  double ang[4];
  double d_tt, d_ft, d_tf, d_ff;
  busy("try 1 of 4...");
  d_tt = turn_drift(true, true, ang[0]);     // how the code is set now
  busy("try 2 of 4...");
  d_ft = turn_drift(false, true, ang[1]);
  busy("try 3 of 4...");
  d_tf = turn_drift(true, false, ang[2]);
  busy("try 4 of 4...");
  d_ff = turn_drift(false, false, ang[3]);
  horizontal_tracker.distance_to_center_flip_set(ODOM_H_FLIP);
  vertical_tracker.distance_to_center_flip_set(ODOM_V_FLIP);
  pros::screen::erase();
  row(0, "FLIP RESULTS   (photo this)");
  row(1, "H flip  V flip   odom thinks it moved");
  row(2, "true    true     %.2f in   (now)", d_tt);
  row(3, "false   true     %.2f in", d_ft);
  row(4, "true    false    %.2f in", d_tf);
  row(5, "false   false    %.2f in", d_ff);
  row(7, "the best one is the smallest. a good one is under 1 in.");
  row(9, "code now has H %d V %d", (int)ODOM_H_FLIP, (int)ODOM_V_FLIP);
  row(10, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// spins each drive motor by itself for a moment and reports how far it turned, which way and how much current it drew.
// a dead, weak or backwards motor stands out. positive "moved" means it turned the way that drives the robot forward
void motor_check() {
  step("MOTOR CHECK", "Each drive motor spins by itself for a second.", "Hold the robot or put it on a block.");
  chassis.drive_mode_set(ez::DISABLE);
  const char* names[4] = {"front left ", "back left  ", "front right", "back right "};
  const int ports[4] = {PORT_DRIVE_LF, PORT_DRIVE_LB, PORT_DRIVE_RF, PORT_DRIVE_RB};   // a negative port means reversed
  double moved[4];
  int amps[4];
  for (int i = 0; i < 4; i++) {
    busy(names[i]);
    int port = std::abs(ports[i]), sign = ports[i] < 0 ? -1 : 1;
    double p0 = pros::c::motor_get_position(port);
    pros::c::motor_move_voltage(port, sign * 5000);
    pros::delay(500);
    amps[i] = pros::c::motor_get_current_draw(port);
    pros::delay(300);
    pros::c::motor_move_voltage(port, 0);
    moved[i] = (pros::c::motor_get_position(port) - p0) * sign;
    pros::delay(600);
  }
  pros::screen::erase();
  row(0, "MOTOR CHECK RESULTS   (photo this)");
  for (int i = 0; i < 4; i++)
    row(2 + i, "%s port %2d  moved %5.0f  %4d mA  %2.0f C", names[i], std::abs(ports[i]), moved[i], amps[i], pros::c::motor_get_temperature(std::abs(ports[i])));
  row(7, "all four should move the same amount, forward (+).");
  row(8, "a 0 is a dead motor, a - is a motor going backwards.");
  row(10, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

// where does the robot really pivot when it turns in place? each pod's distance from the pivot is (how far it rolled) / (angle turned).
// the spin test gave 4.273 in behind and 0.431 in left. if a PID turn gives different numbers, the robot is pivoting somewhere else,
// and by how much tells which way
static void pivot_turn(double deg, int speed, double& behind, double& left) {
  chassis.pid_targets_reset();
  horizontal_tracker.reset();
  vertical_tracker.reset();
  double a0 = chassis.drive_imu_get();
  chassis.pid_turn_relative_set(deg, speed);
  chassis.pid_wait();
  pros::delay(500);
  double th = (chassis.drive_imu_get() - a0) * PI / 180.0;
  behind = th != 0 ? -horizontal_tracker.get() / th : 0;   // the sideways pod is behind the pivot when this is positive
  left = th != 0 ? vertical_tracker.get() / th : 0;        // the forward pod is left of the pivot when this is positive
  chassis.pid_turn_relative_set(-deg, speed);               // turn back
  chassis.pid_wait();
  pros::delay(400);
}

void pivot_check() {
  step("PIVOT CHECK", "The robot turns in place a few times", "(and back). Keep clear of it.");
  double b[3], l[3];
  busy("90 degrees, speed 100...");
  pivot_turn(90, 100, b[0], l[0]);
  busy("90 degrees, speed 50...");
  pivot_turn(90, 50, b[1], l[1]);
  busy("180 degrees, speed 100...");
  pivot_turn(180, 100, b[2], l[2]);
  const char* names[3] = {"90 deg fast", "90 deg slow", "180 deg    "};
  pros::screen::erase();
  row(0, "PIVOT RESULTS   (photo this)");
  row(1, "spin test said: pod %.2f behind, %.2f left", std::fabs(ODOM_HORIZONTAL_OFFSET), ODOM_VERTICAL_OFFSET);
  for (int i = 0; i < 3; i++) row(3 + i, "%s  behind %.2f  left %.2f", names[i], b[i], l[i]);
  row(7, "behind bigger than %.2f: it pivots farther FORWARD", std::fabs(ODOM_HORIZONTAL_OFFSET));
  row(8, "behind smaller: it pivots farther BACK");
  row(10, "A = done");
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  pros::screen::erase();
}

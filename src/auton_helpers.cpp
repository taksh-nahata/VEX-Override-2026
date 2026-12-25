#include "main.h"
#include <cmath>

namespace auton {

void start(double x, double y, double heading_deg) { chassis.odom_xyt_set(x, y, heading_deg); }

void drive(double inches, int speed) {
  chassis.pid_drive_set(inches, speed, true);
  chassis.pid_wait();
}

void turn(double degrees, int speed) {
  chassis.pid_turn_relative_set(degrees, speed);
  chassis.pid_wait();
}

void turn_to(double heading_deg, int speed) {
  chassis.pid_turn_set(heading_deg, speed);
  chassis.pid_wait();
}

void face(double x, double y, int speed) {
  chassis.pid_turn_set({x * 1_in, y * 1_in}, ez::fwd, speed);
  chassis.pid_wait();
}

void go_to(double x, double y, int speed) {
  chassis.pid_odom_set({{x * 1_in, y * 1_in}, ez::fwd, speed}, true);
  chassis.pid_wait();
}

void go_to(double x, double y, double heading_deg, int speed) {
  chassis.pid_odom_set({{x * 1_in, y * 1_in, heading_deg * 1_deg}, ez::fwd, speed}, true);
  chassis.pid_wait();
}

void go_to_facing(double x, double y, double heading_deg, int speed, double handover_in) {
  chassis.pid_odom_set({{x * 1_in, y * 1_in, heading_deg * 1_deg}, ez::fwd, speed}, true);
  std::uint32_t t0 = pros::millis();
  while (chassis.drive_mode_get() != ez::DISABLE && pros::millis() - t0 < 6000 &&
         std::hypot(chassis.odom_x_get() - x, chassis.odom_y_get() - y) > handover_in)
    pros::delay(10);
  chassis.pid_turn_set(heading_deg * 1_deg, speed);   // takes over from the odom move
  chassis.pid_wait();
}

void back_to(double x, double y, int speed) {
  chassis.pid_odom_set({{x * 1_in, y * 1_in}, ez::rev, speed}, true);
  chassis.pid_wait();
}

void wait(int ms) { pros::delay(ms); }

void seat(double x, double y) {
  double deg = chassis.odom_theta_get(), h = deg * M_PI / 180.0;
  double dx = x - chassis.odom_x_get(), dy = y - chassis.odom_y_get();
  double ahead = dx * std::sin(h) + dy * std::cos(h), side = dx * std::cos(h) - dy * std::sin(h);
  if (std::hypot(ahead, side) > 4.0) return;   // too big to be drift: a bad reading
  if (std::fabs(side) > 1.25) {   // it can't step sideways: back off, drive in again on the corrected odom, square up
    drive(-6, 60);
    go_to(x, y, 50);
    turn_to(deg, 60);
  } else if (std::fabs(ahead) > 0.75) drive(ahead, 50);
}

void drive_until_grab(double x, double y) {
  if (claw::grabbed()) { chassis.pid_wait(); return; }   // already holding one: nothing to detect
  std::uint32_t t0 = pros::millis(), moved_at = t0;
  double px = chassis.odom_x_get(), py = chassis.odom_y_get();
  while (pros::millis() - t0 < 4000 && pros::millis() - moved_at < 300) {
    double left = std::hypot(x - chassis.odom_x_get(), y - chassis.odom_y_get());
    if (claw::grabbed() && left < 10) {   // only near the spot: a bump further out is not the piece
      pros::delay(60);                    // pulls it in the last bit
      chassis.drive_mode_set(ez::DISABLE);
      chassis.drive_set(0, 0);
      return;
    }
    if (left < 1) break;
    if (std::hypot(chassis.odom_x_get() - px, chassis.odom_y_get() - py) > 0.25) px = chassis.odom_x_get(), py = chassis.odom_y_get(), moved_at = pros::millis();
    pros::delay(10);
  }
  chassis.pid_wait();
}

void regrab(double x, double y) {
  double h = chassis.odom_theta_get() * M_PI / 180.0;
  claw::close();
  drive(-6, 60);
  align::fix();   // a new reading from further back
  go_to(x + 2 * std::sin(h), y + 2 * std::cos(h), 40);   // 2 in deeper than the first try
  claw::grab(600);
}

double along(double x, double y) {
  double h = chassis.odom_theta_get() * M_PI / 180.0;
  return (x - chassis.odom_x_get()) * std::sin(h) + (y - chassis.odom_y_get()) * std::cos(h);
}

void square_to(double deg, double x, double y) {
  chassis.pid_turn_exit_condition_set(80_ms, 0.7_deg, 200_ms, 1.5_deg, 500_ms, 500_ms);
  turn_to(deg, 100);
  if (std::fabs(std::remainder(deg - chassis.odom_theta_get(), 360.0)) > 1.0) turn_to(deg, 100);
  if (align::fix()) {
    double h = deg * M_PI / 180.0;
    double off = (chassis.odom_x_get() - x) * std::cos(h) - (chassis.odom_y_get() - y) * std::sin(h);   // + = right of the line
    if (std::fabs(off) > 0.75 && std::fabs(off) < 4.0) {   // angled 8 in back, then square again
      turn_to(deg + std::asin(off / 8.0) * 180.0 / M_PI, 80);
      drive(-8, 60);
      turn_to(deg, 80);
    }
  }
  chassis.pid_turn_exit_condition_set(90_ms, 1.5_deg, 250_ms, 4_deg, 500_ms, 500_ms);   // back to default_constants()
}

void ease_in(double x, double y, int fast, int slow) {
  if (along(x, y) > 10) {
    chassis.pid_drive_set((along(x, y) - 10) * 1_in, fast);
    chassis.pid_wait_quick_chain();
  }
  drive(along(x, y), slow);
}

void reload(double x, double y) {
  drive(-4, 60);
  claw::close();
  drive(along(x, y) + 1, 35);
  claw::grab(600);
}

// waits until the drive has really stopped (pid_wait can return while it is still creeping or wobbling), 80 ms of standing still, or max_ms
void settle(int max_ms) {
  std::uint32_t t0 = pros::millis();
  int still = 0;
  while (pros::millis() - t0 < (std::uint32_t)max_ms && still < 8) {
    double rpm = std::fabs(pros::c::motor_get_actual_velocity(std::abs(PORT_DRIVE_LF))) + std::fabs(pros::c::motor_get_actual_velocity(std::abs(PORT_DRIVE_RF)));
    still = rpm < 20 ? still + 1 : 0;
    pros::delay(10);
  }
}

void tight_stops(bool on) {   // the false values are the same as default_constants() in autons.cpp
  if (on) chassis.pid_odom_drive_exit_condition_set(30_ms, 0.25_in, 100_ms, 0.75_in, 500_ms, 750_ms);   // 48 in test (12-11): stopped 0.3-0.7 in short with 0.5 / 1.5, so the exits are halved
  else chassis.pid_odom_drive_exit_condition_set(30_ms, 1_in, 100_ms, 3_in, 500_ms, 750_ms);
}

void fast_stops() {
  chassis.pid_odom_drive_exit_condition_set(30_ms, 0.25_in, 100_ms, 0.75_in, 250_ms, 400_ms);
}

void lift_after(double travel_in, double height) {
  double x0 = chassis.odom_x_get(), y0 = chassis.odom_y_get();
  std::uint32_t t0 = pros::millis();
  while (chassis.drive_mode_get() != ez::DISABLE && pros::millis() - t0 < 3000 &&
         std::hypot(chassis.odom_x_get() - x0, chassis.odom_y_get() - y0) < travel_in)
    pros::delay(10);
  lift::go_async(height);   // doesn't wait: the drive carries on while the lift goes
}

static volatile int lift_when_epoch = 0;
void lift_when_cancel() { lift_when_epoch++; }   // run_selected_auton calls this when the auton ends

void lift_when(double x, double y, double height, double radius) {
  int epoch = lift_when_epoch;
  pros::Task([=] {
    std::uint32_t t0 = pros::millis();
    while (epoch == lift_when_epoch && pros::millis() - t0 < 6000 && std::hypot(chassis.odom_x_get() - x, chassis.odom_y_get() - y) > radius) pros::delay(10);
    if (epoch == lift_when_epoch) lift::go_async(height);   // 6 s and it never got there (blocked, or a different path): goes anyway
  });
}

void claw_close_when(double x, double y) {   // closes the claw once the robot is within 2 in of this spot: a long fast approach must not arrive with the claw already shut
  int epoch = lift_when_epoch;
  pros::Task([=] {
    std::uint32_t t0 = pros::millis();
    while (epoch == lift_when_epoch && pros::millis() - t0 < 6000 && std::hypot(chassis.odom_x_get() - x, chassis.odom_y_get() - y) > 2.0) pros::delay(10);
    if (epoch == lift_when_epoch) claw::close();
  });
}

void wait_for_grab(int timeout_ms) {
  std::uint32_t t0 = pros::millis();
  while (!claw::closed() && chassis.drive_mode_get() != ez::DISABLE && pros::millis() - t0 < (std::uint32_t)timeout_ms) pros::delay(10);
  chassis.drive_mode_set(ez::DISABLE);
}

toggles::Color alliance = toggles::BLUE;

void flip_toggles(int timeout_ms) { toggles::go_to(alliance, timeout_ms); }
void flip_toggles_async(int timeout_ms) { pros::Task([=] { toggles::go_to(alliance, timeout_ms); }); }   // the flip runs while the robot drives off (it held the start up 0.45 s)

}  // namespace auton

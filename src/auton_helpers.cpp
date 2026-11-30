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

void wait_for_grab(int timeout_ms) {
  std::uint32_t t0 = pros::millis();
  while (!claw::closed() && chassis.drive_mode_get() != ez::DISABLE && pros::millis() - t0 < (std::uint32_t)timeout_ms) pros::delay(10);
  chassis.drive_mode_set(ez::DISABLE);
}

toggles::Color alliance = toggles::RED;

void flip_toggles(int timeout_ms) { toggles::go_to(alliance, timeout_ms); }

}  // namespace auton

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
  double h = chassis.odom_theta_get() * M_PI / 180.0;
  double miss = (x - chassis.odom_x_get()) * std::sin(h) + (y - chassis.odom_y_get()) * std::cos(h);
  if (std::fabs(miss) > 0.75 && std::fabs(miss) < 4.0) drive(miss, 50);   // under 0.75 in is noise, over 4 in is a bad reading
}

void regrab() {
  claw::close();
  drive(-4, 60);
  drive(6, 40);   // 2 in deeper than the first try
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

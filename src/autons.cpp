#include "main.h"

void default_constants() {
  chassis.pid_drive_constants_set(20.0, 0.0, 100.0);
  chassis.pid_heading_constants_set(11.0, 0.0, 20.0);
  chassis.pid_turn_constants_set(3.0, 0.05, 20.0, 15.0);
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);
  chassis.pid_odom_angular_constants_set(6.5, 0.0, 52.5);    // turning during odom moves
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 32.5);  // turning during boomerang moves

  chassis.pid_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 500_ms);
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  chassis.pid_odom_drive_exit_condition_set(90_ms, 1_in, 250_ms, 3_in, 500_ms, 750_ms);

  chassis.slew_turn_constants_set(5_deg, 50);
  chassis.slew_drive_constants_set(3_in, 70);
  chassis.slew_swing_constants_set(3_in, 80);

  chassis.pid_turn_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  chassis.odom_turn_bias_set(0.9);             // 1.0 = turns fully prioritized over driving
  chassis.odom_look_ahead_set(7_in);           // how far ahead on the path it aims
  chassis.odom_boomerang_distance_set(16_in);  // max distance of the boomerang carrot point
  chassis.odom_boomerang_dlead_set(0.625);     // how aggressive boomerang ends are
}

// the lift only moves while update() is being called, so this keeps calling it until it gets there
void lift_wait(std::uint32_t timeout_ms = 1000) {
  std::uint32_t start = pros::millis();
  while (lift::is_homing() && pros::millis() - start < timeout_ms) {
    lift::update(0);
    pros::delay(10);
  }
}

// Cup+Goal R. positions are x, y in inches from the start, +y is forward and +x is right
void auton_button_1() {
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // starting pose
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 0_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{8.5_in, 11_in, 55_deg}, ez::fwd, 90}, true);  // the goal
  lift::go_to_height(5.5);  // alliance goal
  lift_wait();
  chassis.pid_wait();
  lift::go_to_height(3.0);
  lift_wait();

  claw::open();   // drop the pin into the goal
  pros::delay(200);
  chassis.pid_odom_set({{-3_in, 9_in}, ez::rev, 100}, true);
  lift::go_to_height(3.0);  // cup pickup
  lift_wait();
  chassis.pid_wait();
  chassis.pid_turn_set({7.5_in,-3_in},fwd,100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{7.5_in, -3_in,170_deg}, ez::fwd, 90}, true);  // the cup
  chassis.pid_wait();
  claw::close();  // grab the cup
  pros::delay(100);
  chassis.pid_odom_set({{-5_in, 15_in}, ez::rev, 100}, true);
  lift::go_to_height(12.0);  // lifts the cup so it doesn't scrape
  lift_wait();
  chassis.pid_wait();
  chassis.pid_turn_set({8.5,11.5},fwd,90);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{8.5_in, 11.5_in}, ez::fwd, 80}, true);  // the goal
  chassis.pid_wait();
  lift::go_to_height(10.0);
  lift_wait();
  claw::open();  // drop the cup into the goal
  pros::delay(200);
  chassis.pid_odom_set({{-5_in, 15_in}, ez::rev, 100}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({-3,45},fwd,90);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-3_in, 45_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
}

// Cup+Goal L, the mirror of R
void auton_button_1_other_side() {
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // starting pose
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{-11_in,11_in, -80_deg}, ez::fwd, 90}, true);  // the goal
  lift::go_to_height(5.5);  // alliance goal
  lift_wait();
  chassis.pid_wait();
  lift::go_to_height(3.0);
  lift_wait();

  claw::open();  // drop the pin into the goal
  pros::delay(200);
  chassis.pid_odom_set({{8_in, 5_in}, ez::rev, 100}, true);
  lift::go_to_height(3.0);  // cup pickup
  lift_wait();
  chassis.pid_wait();
  chassis.pid_odom_set({{{-4_in, 3_in}, ez::fwd, 90},
                      {{-8_in, -7_in, -165_deg}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  claw::close();  // grab the cup
  pros::delay(100);
  chassis.pid_odom_set({{5_in, 10_in}, ez::rev, 100}, true);
  lift::go_to_height(12.0);  // lifts the cup so it doesn't scrape
  lift_wait();
  chassis.pid_wait();
  chassis.pid_turn_set({-11_in, 7_in}, fwd, 90);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-11_in, 7_in}, ez::fwd, 70}, true);  // the goal
  chassis.pid_wait();
  lift::go_to_height(10.0);
  lift_wait();
  claw::open();  // drop the cup into the goal
  pros::delay(200);
  chassis.pid_odom_set({{5_in, 15_in}, ez::rev, 100}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({3, 45}, fwd, 90);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{3_in, 45_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
}

void auton_right_skills() {
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // starting pose
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 120}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{{0_in, 5_in}, ez::fwd, 90},
                        {{10.5_in, 11_in, 56_deg}, ez::fwd, 90}}, true);  // the goal
  lift::go_to_height(5.5);  // alliance goal
  lift_wait();
  chassis.pid_wait();
  lift::go_to_height(3.0);
  lift_wait();
  claw::open();   // drop the pin into the goal
  pros::delay(300);
  chassis.pid_odom_set({{-3_in, 4_in}, ez::rev, 100}, true);
  lift::go_to_height(5.0);  // cup pickup
  lift_wait();
  chassis.pid_wait();
  chassis.pid_turn_set({-8_in, 7_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  claw::close_when_pin();  // cup is around 9, 34
  chassis.pid_odom_set({{{-5_in, 7_in}, ez::fwd, 90},
                      {{10_in, 34_in, 45_deg}, ez::fwd, 60},
                      {{13_in, 37_in, 45_deg}, ez::fwd, 40}}, true);  // last point is past the cup in case it's farther
  std::uint32_t start = pros::millis();
  while (!claw::closed() && chassis.drive_mode_get() != ez::DISABLE && pros::millis() - start < 4000) pros::delay(10);
  chassis.drive_mode_set(ez::DISABLE);  // stops driving once the claw closes
  pros::delay(200);
  chassis.pid_turn_set({14_in, 14_in}, ez::fwd, 80);
  lift::go_to_height(18.0);
  lift_wait();
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{14_in, 14_in, 140_deg}, ez::fwd, 80}, true);
  chassis.pid_wait();
  lift::go_to_height(10.0);
  lift_wait();
  claw::open();  // drop the cup into the goal
  pros::delay(200);
  chassis.pid_odom_set({{-5_in, 45_in}, ez::rev, 100}, true);
  chassis.pid_wait();
}

// left side of auton_right_skills, mirrored: x and headings flipped
void auton_left_skills() {
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // starting pose
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 120}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{{0_in, 5_in}, ez::fwd, 90},
                        {{-11.5_in, 11_in, -59_deg}, ez::fwd, 90}}, true);  // the goal
  lift::go_to_height(7);  // alliance goal
  lift_wait();
  chassis.pid_wait();
  lift::go_to_height(3.5);
  lift_wait();
  claw::open();   // drop the pin into the goal
  pros::delay(300);
  chassis.pid_odom_set({{3_in, 4_in}, ez::rev, 100}, true);
  lift::go_to_height(5.0);  // cup pickup
  lift_wait();
  chassis.pid_wait();
  chassis.pid_turn_set({8_in, 7_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  claw::close_when_pin();  // cup is around -9, 34
  chassis.pid_odom_set({{{5_in, 7_in}, ez::fwd, 90},
                      {{-10_in, 34_in, -45_deg}, ez::fwd, 60},
                      {{-13_in, 37_in, -45_deg}, ez::fwd, 40}}, true);  // last point is past the cup in case it's farther
  std::uint32_t start = pros::millis();
  while (!claw::closed() && chassis.drive_mode_get() != ez::DISABLE && pros::millis() - start < 4000) pros::delay(10);
  chassis.drive_mode_set(ez::DISABLE);  // stops driving once the claw closes
  pros::delay(200);
  chassis.pid_turn_set({-14_in, 14_in}, ez::fwd, 80);
  lift::go_to_height(18.0);
  lift_wait();
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-14_in, 14_in, -140_deg}, ez::fwd, 80}, true);
  chassis.pid_wait();
  lift::go_to_height(10.0);
  lift_wait();
  claw::open();  // drop the cup into the goal
  pros::delay(200);
  chassis.pid_odom_set({{5_in, 45_in}, ez::rev, 100}, true);
  chassis.pid_wait();
}

void skills_auton() {
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);  // starting pose
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, 5_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{0_in, -5_in}, ez::rev, 120}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{{0_in, 5_in}, ez::fwd, 90},
                        {{10.5_in, 11_in, 56_deg}, ez::fwd, 90}}, true);  // the goal
  lift::go_to_height(6.5);  // alliance goal
  lift_wait();
  chassis.pid_wait();
  lift::go_to_height(3.0);
  lift_wait();
  claw::open();   // drop the pin into the goal
  pros::delay(300);
  chassis.pid_odom_set({{-3_in, 4_in}, ez::rev, 100}, true);
  lift::go_to_height(5.0);  // cup pickup
  lift_wait();
  chassis.pid_wait();
  chassis.pid_turn_set({-8_in, 7_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  claw::close_when_pin();  // cup is around 9, 34
  chassis.pid_odom_set({{{-5_in, 7_in}, ez::fwd, 90},
                      {{10_in, 34_in, 45_deg}, ez::fwd, 60},
                      {{13_in, 37_in, 45_deg}, ez::fwd, 40}}, true);  // last point is past the cup in case it's farther
  std::uint32_t start = pros::millis();
  while (!claw::closed() && chassis.drive_mode_get() != ez::DISABLE && pros::millis() - start < 4000) pros::delay(10);
  chassis.drive_mode_set(ez::DISABLE);  // stops driving once the claw closes
  pros::delay(200);
  chassis.pid_turn_set({14_in, 14_in}, ez::fwd, 80);
  lift::go_to_height(18.0);
  lift_wait();
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{14_in, 14_in, 130_deg}, ez::fwd, 80}, true);
  chassis.pid_wait();
  lift::go_to_height(10.0);
  lift_wait();
  claw::open();  // drop the cup into the goal
  pros::delay(200);
  chassis.pid_odom_set({{0_in, 32_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({20,35}, ez::fwd, 80);
  lift::go_to_height(4.5);
  lift_wait();
  chassis.pid_wait_quick_chain();
  claw::close_when_pin();  // pin is around 25, 10. armed after backing off so it doesn't see the cup we just dropped
  chassis.pid_odom_set({{20_in, 35_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({40, 9.5}, ez::fwd, 80);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{{43_in, 9.5_in}, ez::fwd, 50},
                        {{46_in, 6.5_in}, ez::fwd, 40}}, true);  // last point is past the pin in case it's farther
  start = pros::millis();
  while (!claw::closed() && chassis.drive_mode_get() != ez::DISABLE && pros::millis() - start < 4000) pros::delay(10);
  chassis.drive_mode_set(ez::DISABLE);
  pros::delay(200);
  chassis.pid_turn_set({12, 9.5}, ez::fwd, 80);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{12_in, 9.5_in}, ez::fwd, 40}, true);
  lift::go_to_height(20.0);
  lift_wait();
  // moves on once we're within 2 in of the goal, or after 2.5 s so it can't get stuck here
  std::uint32_t arrive_start = pros::millis();
  while (pros::millis() - arrive_start < 2500 &&
         !(std::fabs(chassis.odom_x_get() - 12) < 2 && std::fabs(chassis.odom_y_get() - 11) < 2))
    pros::delay(10);
  lift::go_to_height(17.0);
  lift_wait();
  claw::open();  // drop the pin into the goal
  pros::delay(200);
  chassis.pid_odom_set({{43_in, 9.5_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({0, 50}, ez::fwd, 80);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{0_in, 50_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
}

// drives 24in then turns 90, for checking the pid
void tune_test() {
  chassis.pid_drive_set(24_in, 90, true);
  chassis.pid_wait();
  chassis.pid_turn_set(90_deg, 90, true);
  chassis.pid_wait();
}

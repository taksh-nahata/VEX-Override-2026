// made by tools/planner.html. Save over src/planned.cpp, upload, pick "Planned" on the Brain.
// PLAN {"name":"planned_auton","start":{"x":62.4,"y":8.4,"h":270},"preload":true,"toggle":true,"robot":{"reach":8.56,"sdeep":1.5,"pdeep":6,"buf":0.5,"clear":1},"steps":[{"type":"score","x":46.64,"y":23.32},{"type":"pickup","x":-23.32,"y":-23.32},{"type":"score","x":46.64,"y":23.32},{"type":"pickup","x":-46.64,"y":-46.64},{"type":"score","x":46.64,"y":23.32}],"v":4,"color":"red","mode":"match","track":false}
#include "main.h"

extern const align::Pose planned_start = {62.4, 8.4, 270};
extern const toggles::Color planned_color = toggles::RED;

namespace {   // ===== TOURNAMENT DAY: change these, upload, run =====
[[maybe_unused]] constexpr int TURN_SPEED = 100;
[[maybe_unused]] constexpr double SPEED_UP_IN = 6.0;   // ramps from 60 to each move's speed over this many inches. 1000 = never faster than 60
[[maybe_unused]] constexpr int SCORE_OPEN_MS = 300;   // wait after opening on a goal
[[maybe_unused]] constexpr int LOADER_SPEED = 55, LOADER_SPEED_END = 30, LOADER_PAUSE_MS = 300;
[[maybe_unused]] constexpr double LOADER_BACK_IN = 2.0;

// S1: step 1, score at field (46.64, 23.32)
constexpr double S1_DEEP = 0.0;    // + goes further in (it stopped short)
constexpr double S1_RIGHT = 0.0;   // + shifts to the robot's right (it arrived left)
constexpr double S1_INX = 0.00 + S1_DEEP * 0.99 + S1_RIGHT * 0.14;
constexpr double S1_INY = 13.60 + S1_DEEP * 0.14 + S1_RIGHT * -0.99;
constexpr double S1X = 7.93 + S1_DEEP * 0.99 + S1_RIGHT * 0.14;
constexpr double S1Y = 14.75 + S1_DEEP * 0.14 + S1_RIGHT * -0.99;

// P2: step 2, pickup at field (-23.32, -23.32)
constexpr double P2_DEEP = 0.0;    // + goes further in (it stopped short)
constexpr double P2_RIGHT = 0.0;   // + shifts to the robot's right (it arrived left)
constexpr double P2_INX = -27.95 + P2_DEEP * -0.36 + P2_RIGHT * 0.93;
constexpr double P2_INY = 75.86 + P2_DEEP * 0.93 + P2_RIGHT * 0.36;
constexpr double P2X = -30.81 + P2_DEEP * -0.36 + P2_RIGHT * 0.93;
constexpr double P2Y = 83.33 + P2_DEEP * 0.93 + P2_RIGHT * 0.36;

// S3: step 3, score at field (46.64, 23.32)
constexpr double S3_DEEP = 0.0;    // + goes further in (it stopped short)
constexpr double S3_RIGHT = 0.0;   // + shifts to the robot's right (it arrived left)
constexpr double S3_INX = -1.83 + S3_DEEP * 0.98 + S3_RIGHT * -0.19;
constexpr double S3_INY = 18.99 + S3_DEEP * -0.19 + S3_RIGHT * -0.98;
constexpr double S3X = 7.99 + S3_DEEP * 0.98 + S3_RIGHT * -0.19;
constexpr double S3Y = 17.10 + S3_DEEP * -0.19 + S3_RIGHT * -0.98;

// P4: step 4, pickup at field (-46.64, -46.64)
constexpr double P4_DEEP = 0.0;    // + goes further in (it stopped short)
constexpr double P4_RIGHT = 0.0;   // + shifts to the robot's right (it arrived left)
constexpr double P4_INX = -49.30 + P4_DEEP * -0.54 + P4_RIGHT * 0.84;
constexpr double P4_INY = 100.18 + P4_DEEP * 0.84 + P4_RIGHT * 0.54;
constexpr double P4X = -53.65 + P4_DEEP * -0.54 + P4_RIGHT * 0.84;
constexpr double P4Y = 106.89 + P4_DEEP * 0.84 + P4_RIGHT * 0.54;

// S5: step 5, score at field (46.64, 23.32)
constexpr double S5_DEEP = 0.0;    // + goes further in (it stopped short)
constexpr double S5_RIGHT = 0.0;   // + shifts to the robot's right (it arrived left)
constexpr double S5_INX = -1.97 + S5_DEEP * 0.99 + S5_RIGHT * -0.14;
constexpr double S5_INY = 18.15 + S5_DEEP * -0.14 + S5_RIGHT * -0.99;
constexpr double S5X = 7.93 + S5_DEEP * 0.99 + S5_RIGHT * -0.14;
constexpr double S5Y = 16.75 + S5_DEEP * -0.14 + S5_RIGHT * -0.99;
}  // namespace

void planned_auton() {
  align::start();
  chassis.slew_drive_constants_set(SPEED_UP_IN * 1_in, 60);
  auton::tight_stops(true);
  auton::fast_stops();
  auton::flip_toggles();
  claw::grab(50);
  claw::keep_closing();

  // step 1: clear the start wall
  chassis.pid_odom_set({{0.00 * 1_in, 4.00 * 1_in}, ez::fwd, 110}, true);
  chassis.pid_wait_quick_chain();

  // step 1: score
  lift::go_async(9.5);
  auton::lift_when(3.97, 14.17, 4.2, 3);   // lowers over the last inches
  chassis.pid_odom_set({{S1_INX * 1_in, S1_INY * 1_in}, ez::fwd, 85}, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set({S1X * 1_in, S1Y * 1_in}, ez::fwd, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{S1X * 1_in, S1Y * 1_in}, ez::fwd, 45}, true);
  chassis.pid_wait();
  if (align::fix()) auton::seat(S1X, S1Y);   // the walls correct the odom, then it moves to where it should be
  lift::move_to(4.2, 800, 0.4);
  claw::open();
  pros::delay(SCORE_OPEN_MS);   // the piece lets go
  lift::go_async(7.7);   // the open claw lifts off it while backing out

  // step 1: back out
  chassis.pid_odom_set({{-3.94 * 1_in, 13.03 * 1_in}, ez::rev, 110}, true);
  chassis.pid_wait_quick_chain();

  // step 2: pickup
  lift::go_async(2);
  claw::close();
  claw::close_now();   // cuts short an open still running from the last score
  chassis.pid_odom_set({{P2_INX * 1_in, P2_INY * 1_in, -20.91 * 1_deg}, ez::fwd, 100}, true);   // one curve
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{P2X * 1_in, P2Y * 1_in}, ez::fwd, 35}, true);
  auton::drive_until_grab(P2X, P2Y);   // stops the moment it has it
  if (!claw::grab(450)) auton::regrab(P2X, P2Y);   // the claw current says it missed: back off and come in again
  claw::keep_closing();

  // step 3: score
  chassis.pid_turn_set({-37.51 * 1_in, 60.25 * 1_in}, ez::fwd, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  lift::go_async(14.2);
  auton::lift_when(4.06, 17.85, 5.4, 3);   // lowers over the last inches
  chassis.pid_odom_set({{{-37.51 * 1_in, 60.25 * 1_in}, ez::fwd, 95},
                        {{-22.04 * 1_in, 27.89 * 1_in}, ez::fwd, 95},
                        {{S3_INX * 1_in, S3_INY * 1_in}, ez::fwd, 95},
                        {{S3X * 1_in, S3Y * 1_in}, ez::fwd, 45}}, true);
  chassis.pid_wait();
  if (align::fix()) auton::seat(S3X, S3Y);   // the walls correct the odom, then it moves to where it should be
  lift::move_to(5.4, 800, 0.4);
  claw::open();
  pros::delay(SCORE_OPEN_MS);   // the piece lets go
  lift::go_async(8.9);   // the open claw lifts off it while backing out

  // step 3: back out
  chassis.pid_odom_set({{4.06 * 1_in, 17.85 * 1_in}, ez::rev, 110}, true);
  chassis.pid_wait_quick_chain();

  // step 4: pickup
  lift::go_async(2);
  claw::close();
  claw::close_now();   // cuts short an open still running from the last score
  chassis.pid_odom_set({{P4_INX * 1_in, P4_INY * 1_in, -32.95 * 1_deg}, ez::fwd, 100}, true);   // one curve
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{P4X * 1_in, P4Y * 1_in}, ez::fwd, 35}, true);
  auton::drive_until_grab(P4X, P4Y);   // stops the moment it has it
  if (!claw::grab(450)) auton::regrab(P4X, P4Y);   // the claw current says it missed: back off and come in again
  claw::keep_closing();

  // step 5: score
  chassis.pid_turn_set({S5_INX * 1_in, S5_INY * 1_in}, ez::fwd, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  lift::go_async(23.9);
  auton::lift_when(3.97, 17.31, 15, 3);   // lowers over the last inches
  chassis.pid_odom_set({{S5_INX * 1_in, S5_INY * 1_in}, ez::fwd, 95}, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set({S5X * 1_in, S5Y * 1_in}, ez::fwd, TURN_SPEED);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{S5X * 1_in, S5Y * 1_in}, ez::fwd, 45}, true);
  chassis.pid_wait();
  if (align::fix()) auton::seat(S5X, S5Y);   // the walls correct the odom, then it moves to where it should be
  lift::move_to(15, 800, 0.4);
  claw::open();
  pros::delay(SCORE_OPEN_MS);   // the piece lets go
  lift::go_async(18.5);   // the open claw lifts off it while backing out

  // step 5: back out
  chassis.pid_odom_set({{0.01 * 1_in, 17.87 * 1_in}, ez::rev, 110}, true);
  chassis.pid_wait();
}

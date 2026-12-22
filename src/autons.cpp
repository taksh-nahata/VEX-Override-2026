#include "main.h"
#include <algorithm>

void default_constants() {
  chassis.pid_drive_constants_set(35.0, 0.0, 200.0);        // kD was 302.6 (auto tuned, 0.7 s to settle, no overshoot): 12-12 test, the move slowed for the last 14 in and crept. 200 brakes later. if it overshoots go back up
  chassis.pid_heading_constants_set(8.0, 0.0, 19.2);         // auto tuned
  chassis.pid_turn_constants_set(4.2, 0.05, 33.6, 15.0);     // auto tuned (TUNE TURN: 0.85 deg overshoot, 0.71 deg final error, 0.74 s)
  chassis.pid_swing_constants_set(6.0, 0.0, 65.0);
  chassis.pid_odom_angular_constants_set(5.0, 0.0, 60.0);    // turning during odom moves
  chassis.pid_odom_boomerang_constants_set(5.8, 0.0, 65.0);  // turning during boomerang moves
  chassis.pid_turn_behavior_set(ez::shortest);   // EZ's default is raw: it turns to the literal number, so from a spun-around heading it goes the long way
  chassis.pid_turn_exit_condition_set(90_ms, 1.5_deg, 250_ms, 4_deg, 500_ms, 500_ms);   // tighter: the tuned turn ends within 1 degree
  chassis.pid_swing_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 500_ms);
  chassis.pid_drive_exit_condition_set(30_ms, 1_in, 100_ms, 4_in, 500_ms, 750_ms);   // EZ 4 beta 7 release values (speed is measured over 30 ms now)
  chassis.pid_odom_turn_exit_condition_set(90_ms, 3_deg, 250_ms, 7_deg, 500_ms, 750_ms);
  // a move is "done" when it's within 1 in for 90 ms, or within 2 in for 400 ms (was 3 in for 250 ms: a slow last few inches counted as done and the lift went down early)
  chassis.pid_odom_drive_exit_condition_set(30_ms, 1_in, 100_ms, 3_in, 500_ms, 750_ms);   // EZ 4 beta 7 release values
  chassis.pid_exit_speed_window_set(30_ms);
  chassis.pid_distance_exit_stop_speed_set(8_in / 1000_ms);   // "stopped" = under 8 in/s. if a slow drive ends early, lower it (4_in / 1000_ms)
  chassis.pid_angle_exit_stop_speed_set(13_deg / 1000_ms);

  chassis.slew_turn_constants_set(5_deg, 50);
  chassis.slew_drive_constants_set(4_in, 60);   // gentler launch (was 3 in from 70): less wheel slip, so odom stays right. the speed ramps up over this distance
  chassis.slew_swing_constants_set(5_deg, 70);   // EZ 4: swing slew is degrees now (the release default)

  chassis.pid_turn_chain_constant_set(5_deg);
  chassis.pid_drive_chain_constant_set(3_in);

  chassis.odom_turn_bias_set(0.9);             // 1.0 = turns fully prioritized over driving
  chassis.odom_look_ahead_set(16_in);          // how far ahead on the path it aims
  chassis.odom_boomerang_distance_set(16_in);  // max distance of the boomerang carrot point
  chassis.odom_boomerang_dlead_set(0.625);     // how aggressive boomerang ends are
}

// Left auton, 3 pins. x, y in inches from the start, +y forward, +x right.
// lift::move_to(height) uses the down-facing distance sensor, and waits until the lift gets there. the drive keeps going while it waits.
void left_auton_blue_3pin() {
  align::start();  // starting pose (0, 0, 0 without wall sensors), and the run is logged
  toggles::go_to(toggles::BLUE);
  chassis.pid_odom_set({{9_in, 15_in, 90_deg}, ez::fwd, 100}, true);  // the goal
  lift::go_async(8);  // alliance goal. go_async starts the lift and carries on, move_to waits until it is there
  chassis.pid_wait();
  lift::move_to(4.0, 200, 1.5);   // opens the claw once it is nearly down, doesn't wait for the last bit
  claw::open();   // drop the pin into the goal
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 120}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({16.5_in, -4.5_in}, ez::fwd, 110);
  lift::go_async(3.0);
  claw::close();  // starts pulling in while it turns and drives to the cup
  chassis.pid_wait_quick_chain();   // the drive that follows re-aims by itself, so the turn doesn't have to finish perfectly
  chassis.pid_odom_set({{15.5_in, -4.5_in, 155_deg}, ez::fwd, 100}, true);  // the cup
  chassis.pid_wait();
  claw::grab(50);  // waits until it has the cup
  claw::keep_closing();  // keeps the claw closed while driving to the goal
  chassis.pid_turn_set(125_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 110}, true);
  lift::go_async(15.0);  // lifts the cup so it doesn't scrape
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{10_in,15_in, 90_deg}, ez::fwd, 110}, true);  // the goal 
  chassis.pid_wait_quick_chain();
  lift::move_to(4.0, 200, 1.5);
  claw::open();   // drop the cup into the goal
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 100}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({8.5_in, 28_in}, ez::fwd, 100);
  lift::go_async(1.65);
  chassis.pid_wait_quick_chain();
  claw::close();  // starts pulling in while it turns and drives to the cup
  chassis.pid_odom_set({{{3.5_in, 21_in}, ez::fwd, 127},
                        {{8.5_in, 28_in}, ez::fwd, 60}}, true);  // the cup: full speed to 8 in short of it, then drops hard to 40
  chassis.pid_wait();
  claw::grab(50);  // waits until it has the cup
  claw::keep_closing();  // keeps the claw closed while driving to the goal
  chassis.pid_turn_set({10_in, 16_in}, ez::fwd, 100);
  lift::go_async(19.0);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{10_in, 16_in, 180_deg}, ez::fwd, 110}, true);
  chassis.pid_wait();
  lift::move_to(10, 200, 1.5);
  claw::open();

}

// Right auton, 3 pins: the left auton mirrored (x and every heading flipped, y and the speeds the same). if you change the left auton,
// change this one the same way.
void right_auton_blue_3pin() {
  align::start();  // starting pose (0, 0, 0 without wall sensors), and the run is logged
  toggles::go_to(toggles::BLUE);
  chassis.pid_odom_set({{-9_in, 15_in, -90_deg}, ez::fwd, 100}, true);  // the goal
  lift::go_async(8);  // alliance goal. go_async starts the lift and carries on, move_to waits until it is there
  chassis.pid_wait();
  lift::move_to(4.0, 200, 1.5);   // opens the claw once it is nearly down, doesn't wait for the last bit
  claw::open();   // drop the pin into the goal
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 120}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({-16.5_in, -4.5_in}, ez::fwd, 110);
  lift::go_async(3.0);
  claw::close();  // starts pulling in while it turns and drives to the cup
  chassis.pid_wait_quick_chain();   // the drive that follows re-aims by itself, so the turn doesn't have to finish perfectly
  chassis.pid_odom_set({{-15.5_in, -4.5_in, -155_deg}, ez::fwd, 100}, true);  // the cup
  chassis.pid_wait();
  claw::grab(50);  // waits until it has the cup
  claw::keep_closing();  // keeps the claw closed while driving to the goal
  chassis.pid_turn_set(-125_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 110}, true);
  lift::go_async(15.0);  // lifts the cup so it doesn't scrape
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-10_in, 15_in, -90_deg}, ez::fwd, 110}, true);  // the goal
  chassis.pid_wait_quick_chain();
  lift::move_to(4.0, 200, 1.5);
  claw::open();   // drop the cup into the goal
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 100}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({-8.5_in, 28_in}, ez::fwd, 100);
  lift::go_async(1.65);
  chassis.pid_wait_quick_chain();
  claw::close();  // starts pulling in while it turns and drives to the cup
  chassis.pid_odom_set({{{-3.5_in, 21_in}, ez::fwd, 127},
                        {{-8.5_in, 28_in}, ez::fwd, 60}}, true);  // the cup: full speed to 8 in short of it, then drops hard to 60
  chassis.pid_wait();
  claw::grab(50);  // waits until it has the cup
  claw::keep_closing();  // keeps the claw closed while driving to the goal
  chassis.pid_turn_set({-10_in, 16_in}, ez::fwd, 100);
  lift::go_async(19.0);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-10_in, 16_in, 180_deg}, ez::fwd, 110}, true);
  chassis.pid_wait();
  lift::move_to(10, 200, 1.5);
  claw::open();
}

void right_rush_toggle() {
  align::start();  // starting pose (0, 0, 0 without wall sensors), and the run is logged
  toggles::go_to(toggles::BLUE);
  chassis.pid_odom_set({{-9_in, 15_in, -90_deg}, ez::fwd, 100}, true);  // the goal
  lift::go_async(8);  // alliance goal. go_async starts the lift and carries on, move_to waits until it is there
  chassis.pid_wait();
  lift::move_to(4.0, 200, 1.5);   // opens the claw once it is nearly down, doesn't wait for the last bit
  claw::open();   // drop the pin into the goal
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 120}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({-16.5_in, -4.5_in}, ez::fwd, 110);
  lift::go_async(3.0);
  claw::close();  // starts pulling in while it turns and drives to the cup
  chassis.pid_wait_quick_chain();   // the drive that follows re-aims by itself, so the turn doesn't have to finish perfectly
  chassis.pid_odom_set({{-15.5_in, -4.5_in, -155_deg}, ez::fwd, 100}, true);  // the cup
  chassis.pid_wait();
  claw::grab(50);  // waits until it has the cup
  claw::keep_closing();  // keeps the claw closed while driving to the goal
  chassis.pid_turn_set(-125_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{0_in, 15_in}, ez::rev, 110}, true);
  lift::go_async(15.0);  // lifts the cup so it doesn't scrape
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-10_in, 15_in, -90_deg}, ez::fwd, 110}, true);  // the goal
  chassis.pid_wait_quick_chain();
  lift::move_to(4.0, 200, 1.5);
  claw::open();   // drop the cup into the goal
  chassis.pid_odom_set({{-10_in, 15_in}, ez::rev, 100}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({-30_in, 28_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
}

// Recorded by pushing the robot through a left-side run (tools/path_to_auton.py, from rec3.csv). NOT the field coordinates of left_auton_blue_3pin: the recording was a smaller run.
void recorded_left() {
  align::start();  // starting pose (0, 0, 0 without wall sensors), and the run is logged for the replay check
  toggles::go_to(toggles::BLUE);
  lift::go_to_height(3.5);
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_odom_set({{10.5_in, 10_in, 90_deg}, ez::fwd, 90}, true);
  lift::go_async(9.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  lift::move_to(6.5, 800, 1.5);
  claw::open();  // pulls in while it drives to the pickup
  pros::delay(200);  // the claw is open, but the lift is still moving down. wait a moment so it doesn't scrape the cone
  lift::move_to(10, 800, 1.5);
  chassis.pid_odom_set({{0_in, 5_in}, ez::rev, 45}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({15.5_in, 36.5_in}, ez::fwd, 100);
  lift::go_async(1.65);   // starts the lift, the drive doesn't wait for it
  claw::close();
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{10_in, 31.5_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{15.5_in, 36.5_in}, ez::fwd, 30}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set({16,16}, ez::fwd, 100);
  lift::go_async(12.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{16_in, 16_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  lift::move_to(10, 200, 1.5);
  claw::open();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{16_in, 25.5_in}, ez::rev, 85}, true);
  lift::go_async(1.7);   // starts the lift, the drive doesn't wait for it
  claw::close();
  chassis.pid_wait_quick_chain();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set({30_in, 17_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{30_in, 17_in}, ez::fwd, 60}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-90_deg, 100);
  lift::go_async(21);   // starts the licft, the drive doesn't wait for it
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{16_in, 13_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  lift::move_to(12, 1000, 1.5);
  claw::open();
}


// recorded_left mirrored: x and every heading flipped, y and the speeds the same. if you change recorded_left, change this one the same way.
void recorded_right() {
  align::start();  // starting pose (0, 0, 0 without wall sensors), and the run is logged for the replay check
  toggles::go_to(toggles::BLUE);
  lift::go_to_height(2);
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_odom_set({{-5.5_in, 6_in}, ez::fwd, 90}, true);
  lift::go_async(9.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  lift::move_to(5.5, 800, 1.5);
  claw::open();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{6_in, 3_in}, ez::rev, 85}, true);
  claw::close();
  chassis.pid_wait();
  chassis.pid_turn_set({-5_in, -4.5_in}, ez::fwd, 110);
  lift::go_async(3.0);
  claw::close();  // starts pulling in while it turns and drives to the cup
  chassis.pid_wait_quick_chain();   // the drive that follows re-aims by itself, so the turn doesn't have to finish perfectly
  chassis.pid_odom_set({{{-3_in, 0_in}, ez::fwd, 90},{{-4.5_in, -4.5_in, -150_deg}, ez::fwd, 70}}, true);  // the cup
  chassis.pid_wait();
  claw::grab(50);  // waits until it has the cup
  claw::keep_closing();  // keeps the claw closed while driving to the goal
  chassis.pid_turn_set(-110_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{6_in, 8_in}, ez::rev, 110}, true);
  lift::go_async(15.0);  // lifts the cup so it doesn't scrape
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{-5.5_in, 10_in, -90_deg}, ez::fwd, 90}, true);  // the goal
  chassis.pid_wait_quick_chain();
  lift::move_to(4.0, 200, 1.5);
  claw::open();   // drop the cup into the goal
}

// 48 in accuracy tests: same start, same distance, driven two ways. Tape-measure where it really stops and compare with the number
// on the controller (odom y, x, heading). The controller line shows what odom thinks, the tape shows the truth.
static void show_stop() {
  auton::settle(800);   // wait until the wheels are actually still
  master.print(1, 0, "y%.2f x%.2f h%.1f   ", chassis.odom_y_get(), chassis.odom_x_get(), chassis.odom_theta_get());
}

void test_drive_48() {   // the tuned drive PID (no odom path), exits only within 0.5 in
  align::start();
  chassis.pid_drive_set(48_in, 90);
  chassis.pid_wait();
  show_stop();
}

void test_odom_48() {   // the odom move the generated autons use, with the tight 0.5 in exits
  align::start();
  auton::tight_stops(true);
  chassis.pid_odom_set({{0_in, 48_in, 0_deg}, ez::fwd, 90}, true);
  chassis.pid_wait();
  show_stop();
}

// made by tools/path_to_auton.py from a 43.2 s recording, 9 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// start measured with the wall sensors: 0.0 in and +0.0 deg from the one you gave (readings agree within 1.49 in)
// register it in auton_options (main.cpp):  {"fourth_auton", fourth_auton, toggles::BLUE, {62.2, 8.3, 270.0}},   // the wall sensors line the robot up with this
void fourth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  // key point 1: the robot's footprint is 2.9 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(0, 0.5, 8);   // the lift was already going up when it left the stop
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{-2.2_in, 13.6_in}, ez::fwd, 90},
                        {{1.9_in, 17.1_in}, ez::fwd, 90},
                        {{10.6_in, 12.6_in, 91_deg}, ez::fwd, 45}}, true);
  lift::go_async(2.7);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  claw::open();
  chassis.pid_drive_set(-11.1_in, 90);   // backs out by what you pushed, from wherever it really stopped (it was against a goal), not to a spot
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_turn_set(42_deg, 100);
  chassis.pid_wait();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{10.2_in, 25.7_in}, ez::fwd, 100},
                        {{14.2_in, 30.2_in}, ez::fwd, 45}}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(61_deg, 100);
  lift::go_async(10);   // starts the lift, the drive doesn't wait for it
  lift::go_async(18.1);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  // key point 7: the robot's footprint is 4.3 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(14.4, 30, 20.4);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({18.4_in, 19.7_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{18.4_in, 19.7_in, 167_deg}, ez::fwd, 90}, true);
  chassis.pid_wait();
  lift::move_to(6.3, 800, 1.5);
  claw::open();
  chassis.pid_drive_set(-11.2_in, 90);   // backs out by what you pushed, from wherever it really stopped (it was against a goal), not to a spot
  chassis.pid_wait();
  lift::move_to(2.7, 800, 1.5);
}

// made by tools/path_to_auton.py from a 33.8 s recording, 7 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 13.3 s: odom says field (52.5, 19.6), the walls say (50.1, 19.6): odom off by -2.4, +0.0 in (right used)
// mark 2 at 28.0 s: odom says field (45.1, 25.7), the wall sensors had no usable reading there (nothing within 20 in)
// start measured with the wall sensors: 0.0 in and +0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"fifth_auton", fifth_auton, toggles::BLUE, {62.1, 10.9, 270.0}},   // the wall sensors line the robot up with this
void fifth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  // key point 1: the robot's footprint is 4.3 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(0, 0, 10.4);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{5.3_in, 17.2_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_odom_set({{3.1_in, 8.3_in}, ez::rev, 80}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_turn_set(76_deg, 100);   // it starts this drive 63 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{9_in, 9.7_in, 71_deg}, ez::fwd, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.3, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{-1.7_in, 5.8_in, 21_deg}, ez::rev, 90}, true);
  chassis.pid_wait_quick_chain();
  auton::lift_when(-1.5, 6.5, 2.1);   // the lift started moving at this spot in the recording
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{10.2_in, 27.8_in}, ez::fwd, 110},
                        {{14.7_in, 32_in}, ez::fwd, 45}}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  // key point 4 (13.7, 24.4) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 5: the robot's footprint is 3.6 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(14.7, 32, 12.8);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({14.8_in, 17_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{14.8_in, 17_in, 173_deg}, ez::fwd, 90}, true);
  chassis.pid_wait();
  lift::move_to(5.9, 800, 1.5);
  claw::open();
  chassis.pid_drive_set(-12.7_in, 90);   // backs out by what you pushed, from wherever it really stopped (it was against a goal), not to a spot
  chassis.pid_wait();
  lift::move_to(2.1, 800, 1.5);
}

void auton_6() {

}

// made by tools/path_to_auton.py from a 34.3 s recording, 6 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 31.7 s: odom says field (47.3, 27.1), the wall sensors had no usable reading there (nothing within 20 in)
// start measured with the wall sensors: 0.0 in and +0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"sixth_auton", sixth_auton, toggles::BLUE, {62.3, 10.3, 270.0}},   // the wall sensors line the robot up with this
void sixth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  // key point 1: the robot's footprint is 4.3 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(0, 0.1, 10.2);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{{-3_in, 5.5_in}, ez::fwd, 90},
                        {{-7_in, 16.5_in}, ez::fwd, 90},
                        {{8.1_in, 12.2_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_turn_set(47_deg, 100);   // it starts this drive 24 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{5_in, 9.3_in}, ez::rev, 80}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_turn_set(87_deg, 100);   // it starts this drive 41 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{12.6_in, 9.6_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{5_in, 8.8_in}, ez::rev, 90},
                        {{-1_in, 8.2_in}, ez::rev, 45}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(56_deg, 100);
  chassis.pid_wait();
  lift::move_to(2.1, 800, 1.5);
  chassis.pid_odom_set({{15.6_in, 32.2_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  // key point 5: the robot's footprint is 3.7 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(15.6, 32.2, 15.5);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(65_deg, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{17.3_in, 29.2_in}, ez::fwd, 100},
                        {{15.1_in, 24.6_in}, ez::fwd, 100},
                        {{16.8_in, 15_in, 175_deg}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  lift::move_to(6.3, 800, 1.5);
  claw::open();
}

// made by tools/path_to_auton.py from a 81.0 s recording, 8 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 28.6 s: odom says field (49.3, 20.3), the walls say (46.4, 20.3): odom off by -2.9, +0.0 in (right used)
// mark 2 at 78.8 s: odom says field (41.3, 30.6), the wall sensors had no usable reading there (nothing within 20 in)
// landmarks: kp1: blue alliance goal 3.25in, moved 5.3 in; kp2: no pin/goal within 14 in of the claw tip (pin at (68.63, 23.32), 20 in), left as recorded; kp5: pin at (23.32, 23.32), moved 7.6 in; kp7: blue alliance goal 3.25in, moved 7.3 in
// start measured with the wall sensors: 0.1 in and -0.0 deg from the one you gave (readings agree within 0.03 in)
// register it in auton_options (main.cpp):  {"seventh_auton", seventh_auton, toggles::BLUE, {62.2, 10.3, 270.0}},   // the wall sensors line the robot up with this
void seventh_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 8.1);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{-2_in, 16.3_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({6_in, 15.9_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{6_in, 15.9_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.1, 800, 1.5);
  claw::open();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{-5.3_in, 16.2_in}, ez::rev, 35}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  lift::move_to(2.1, 800, 1.5);
  chassis.pid_turn_set(42_deg, 100);
  chassis.pid_wait();
  // key point 4 (8.9, 33.2) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(8.9, 33.2, 8.9);   // the lift started moving at this spot in the recording
  auton::claw_close_when(9.1, 34.3);  // closes 3.5 in before the pickup, in the background
  chassis.pid_odom_set({{{6.1_in, 30.9_in}, ez::fwd, 100},
                        {{11.3_in, 37_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(174_deg, 100);
  chassis.pid_wait();
  // key point 7: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(13.7, 30.6, 16.3);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{13.4_in, 30.7_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({13.2_in, 22.7_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{13.2_in, 22.7_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(6, 800, 1.5);
  claw::open();
}

// made by tools/path_to_auton.py from a 54.9 s recording, 9 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 34.5 s: odom says field (26.5, 26.9), the wall sensors had no usable reading there (nothing within 20 in)
// mark 2 at 50.3 s: odom says field (44.4, 26.0), the wall sensors had no usable reading there (nothing within 20 in)
// landmarks: kp1: blue alliance goal 3.25in, moved 3.4 in; kp3: no pin/goal within 14 in of the claw tip (pin at (23.32, 23.32), 23 in), left as recorded; kp5: pin at (23.32, 23.32), moved 5.2 in; kp7: blue alliance goal 3.25in, moved 5.6 in
// start measured with the wall sensors: 1.9 in and +0.0 deg from the one you gave (readings agree within 1.40 in)
// register it in auton_options (main.cpp):  {"eighth_auton", eighth_auton, toggles::BLUE, {62.4, 8.4, 270.0}},   // the wall sensors line the robot up with this
void eighth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 11.6);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{-0.1_in, 15.6_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({7.9_in, 15.7_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{7.9_in, 15.7_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(5.1, 800, 1.5);
  claw::open();
  // key point 2 (-4.3, 15.3) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{3.1_in, 15.4_in}, ez::rev, 90},
                        {{-4.9_in, 14.9_in}, ez::rev, 35}}, true);
  lift::go_async(2);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_turn_set(46_deg, 100);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  // key point 4 (7.1, 28.3) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::claw_close_when(11.3, 34.3);  // closes 3.5 in before the pickup, in the background
  chassis.pid_odom_set({{{8.5_in, 30.7_in}, ez::fwd, 100},
                        {{13.4_in, 37_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(174_deg, 100);
  lift::go_async(6);   // starts the lift, the drive doesn't wait for it
  lift::go_async(15.1);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_odom_set({{14.6_in, 30.8_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({14.8_in, 22.8_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{14.8_in, 22.8_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(5.3, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{14.5_in, 30.8_in}, ez::rev, 80}, true);
  chassis.pid_wait();
}

// made by tools/path_to_auton.py from a 83.5 s recording, 17 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 18.5 s: odom says field (50.0, 19.2), the walls say (47.0, 19.2): odom off by -3.0, +0.0 in (right, left used)
// mark 2 at 32.2 s: odom says field (25.8, 27.6), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 45.6 s: odom says field (45.0, 25.8), the wall sensors had no usable reading there (nothing within 20 in)
// mark 4 at 59.5 s: odom says field (53.1, 48.1), the walls say (53.1, 54.4): odom off by +0.0, +6.3 in (back, left used)
// mark 5 at 72.2 s: odom says field (52.8, 34.5), the walls say (47.2, 34.5): odom off by -5.6, +0.0 in (left used)
// landmarks: kp1: blue alliance goal 3.25in, moved 4.5 in; kp6: pin at (23.32, 23.32), moved 5.9 in; kp8: blue alliance goal 3.25in, moved 5.9 in; kp11: pin at (46.64, 46.64), moved 8.9 in; kp14: blue alliance goal 3.25in, moved 7.3 in
// start measured with the wall sensors: 1.9 in and +0.0 deg from the one you gave (readings agree within 1.38 in)
// register it in auton_options (main.cpp):  {"ninth_auton", ninth_auton, toggles::BLUE, {62.4, 8.4, 270.0}},   // the wall sensors line the robot up with this
void ninth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 9.5);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{-0.1_in, 16_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({7.9_in, 15.9_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{7.9_in, 15.9_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{-6.4_in, 15.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 3 (-6.1, 14.9) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set(44_deg, 100);
  chassis.pid_wait();
  // key point 5 (8.6, 31.0) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(-3.6, 17.5, 2);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{{8.3_in, 30.9_in}, ez::fwd, 100},
                        {{13.3_in, 37.1_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_turn_set(177_deg, 100);
  lift::go_async(14.2);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_odom_set({{14.9_in, 30.8_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({14.9_in, 22.8_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{14.9_in, 22.8_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(5.4, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{14.8_in, 40.5_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  // key point 10 (14.8, 41.2) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(14.8, 41.2, 2);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set({31.1_in, 23.5_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{31.1_in, 23.5_in}, ez::fwd, 110},
                        {{36.5_in, 17.7_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 12 (36.7, 18.4) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 13 (33.7, 16.5) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(36.5, 17.6, 23.9);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set({30_in, 15.4_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{30_in, 15.4_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({22_in, 15.6_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{22_in, 15.6_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(15, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{32.5_in, 15_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(2.6, 800, 1.5);
  // key point 16: the robot's footprint is 1.4 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  chassis.pid_turn_set({19.4_in, 26.9_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{19.4_in, 26.9_in}, ez::fwd, 110},
                        {{-1.2_in, 53.8_in}, ez::fwd, 110}}, true);
  chassis.pid_wait();
}

// ninth_auton's route with the dead time cut. run19 (first try) was too aggressive: it skipped the toggle wait, quick-chained a FAST drive (overshot the lead point and the first goal
// ended 3.6 in off), so this one keeps ninth's stops everywhere the robot is moving fast. What is different from ninth_auton:
//  - after a pickup it turns straight at the goal and drives in one move (no lead point, stop, small turn, stop); the goal-facing end point is recomputed for that heading so the claw
//    still lands on the same spot of the goal
//  - turns end with pid_wait_quick_chain (3 deg): the robot is not moving then, and the odom move after it steers onto its point
//  - the lift lowers over the last ~4 in of each score's straight instead of after it
//  - ends right after the third score opens
void tenth_auton() {
  align::start();
  auton::tight_stops(true);
  chassis.pid_turn_chain_constant_set(3_deg);
  auton::flip_toggles();   // waits until the toggles are the right color
  claw::grab(50);
  claw::keep_closing();
  auton::lift_when(0, 0, 9.5);
  // first goal (as ninth)
  chassis.pid_odom_set({{-0.1_in, 16_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({7.9_in, 15.9_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(5.4, 15.9, 4.2);   // lowers over the last inches of the straight
  chassis.pid_odom_set({{7.9_in, 15.9_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  align::fix();
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal
  chassis.pid_odom_set({{-6.4_in, 15.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();
  chassis.pid_turn_set(44_deg, 100);
  chassis.pid_wait_quick_chain();
  // second pickup (as ninth)
  auton::lift_when(-3.6, 17.5, 2);
  chassis.pid_odom_set({{{8.3_in, 30.9_in}, ez::fwd, 100},
                        {{13.3_in, 37.1_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
  // second score: turn at the goal and drive in, one move
  chassis.pid_turn_set({14.34_in, 22.78_in}, ez::fwd, 100);
  lift::go_async(14.2);
  chassis.pid_wait_quick_chain();
  auton::lift_when(14.1, 25.3, 5.4);
  chassis.pid_odom_set({{{13.7_in, 30.8_in}, ez::fwd, 100},
                        {{14.34_in, 22.78_in}, ez::fwd, 70}}, true);
  chassis.pid_wait();
  lift::move_to(5.4, 800, 1.5);
  claw::open();
  claw::close();
  chassis.pid_odom_set({{14.8_in, 40.5_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  // third pickup (as ninth)
  auton::lift_when(14.8, 41.2, 2);
  chassis.pid_turn_set({31.1_in, 23.5_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{{31.1_in, 23.5_in}, ez::fwd, 110},
                        {{36.5_in, 17.7_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
  auton::lift_when(36.5, 17.6, 23.9);
  // third score: turn at the goal and drive in, one move
  chassis.pid_turn_set({21.97_in, 16.28_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(24.5, 16.5, 15);
  chassis.pid_odom_set({{{29.9_in, 17.1_in}, ez::fwd, 100},
                        {{21.97_in, 16.28_in}, ez::fwd, 70}}, true);
  chassis.pid_wait();
  align::fix();
  lift::move_to(15, 800, 1.5);
  claw::open();
}

// run22.csv (12-21), rebuilt 12-22 after run23: the points are the ones RECORDED (--walls-only: the wall sensors correct the forward drift at the marks, nothing is snapped to the
// CAD). Snapping to the CAD pins/goals had moved every point 3-8 in outward in x and the robot stopped short of every goal and pin: this field is tilted, the CAD is not.
// Same structure as tenth_auton: direct turn-and-drive into scores 2 and 3 (end points recomputed for that heading), the lift lowering over the last inches of each straight,
// quick-chained turns, ends after the third score.
void eleventh_auton() {
  align::start();
  auton::tight_stops(true);
  auton::fast_stops();
  chassis.pid_turn_chain_constant_set(3_deg);
  auton::flip_toggles();   // waits until the toggles are the color picked in the auton list (main.cpp)
  claw::grab(50);
  claw::keep_closing();
  auton::lift_when(0, 0, 7.6);
  // first goal
  chassis.pid_odom_set({{-1.3_in, 13.6_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({-9.3_in, 14.3_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(-9.3, 14.3, 4.2, 5);   // lowers over the last inches of the straight
  chassis.pid_odom_set({{-9.3_in, 14.3_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal
  chassis.pid_odom_set({{4.6_in, 12.6_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  // second pickup
  auton::lift_when(2.4, 15.4, 2, 4.5);
  chassis.pid_turn_set({-15.3_in, 37.2_in}, ez::fwd, 100);   // was -18.3: 3 in too far in (run24, run25)
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{{-10.3_in, 31.0_in}, ez::fwd, 110},
                        {{-15.3_in, 37.2_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
  // second score: turn at the goal and drive in, one move
  chassis.pid_turn_set({-18.52_in, 20.84_in}, ez::fwd, 100);
  lift::go_async(18.4);
  chassis.pid_wait_quick_chain();
  auton::lift_when(-18.52, 20.84, 6.1, 5);
  chassis.pid_odom_set({{{-16.4_in, 31.6_in}, ez::fwd, 100},
                        {{-16.52_in, 20.84_in}, ez::fwd, 70}}, true);   // run27: stopped ~3 in short of the goal, so this is 3 in further in
  chassis.pid_wait();
  lift::move_to(6.1, 800, 1.5);
  claw::open();
  claw::close();
  chassis.pid_odom_set({{-18.5_in, 39.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  // third pickup
  lift::go_async(2.1);
  chassis.pid_turn_set({-37.2_in, 19.9_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{{-37.2_in, 19.9_in}, ez::fwd, 110},
                        {{-42.8_in, 14.2_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
  lift::go_async(19.6);
  // third score: turn to a lead point on the goal's line, then one move through it into the goal. the last stretch always runs along the goal's line, so the angle
  // does not depend on where the pickup ended (run25: it stopped 6 in early and the drop was 26 deg off), and there is no stop at the lead point (run27: 0.7 s)
  chassis.pid_turn_set({-35.1_in, 14.1_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(-24.12, 13.96, 9.6, 5);
  chassis.pid_odom_set({{{-35.1_in, 14.1_in}, ez::fwd, 100},
                        {{-24.12_in, 13.96_in}, ez::fwd, 80}}, true);   // 3 in further in (run27)
  chassis.pid_wait();
  lift::move_to(9.6, 800, 1.5);
  claw::open();
}

// ---- skills (skills2.csv, 12-21) ---------------------------------------------------------------------------------------------------------------------------------------
// start {62.4, 10.4, 270}. everything is odom inches from that start. 6 scores: 3 on goal A like the left auton (the last two from pins, P1 and P2), then 3 matchloads from the
// corner, each scored on goal B. the recording drifted 4-9 in at the end of the run, so the points are the recorded ones moved by what the wall sensors said at the marks
// (tools/path_to_auton.py), not the raw recorded numbers. every goal's stack grows, so the open height does too (A 4.5 / 5.3 / 11.8, B 4.1 / 5.2 / 13.0).
// after the last score it drives up the lane, along the top wall and down the middle line, claw open and low, as recorded.
namespace {
constexpr double SKILLS_X_SHIFT = 3.0;
// tuning, in inches, in the odom frame (X = up the field = odom y, Y = across = odom x). skills7 feedback: pickup 1 and score 2 were too short in X, goal B stops needed more X
constexpr double P1_X = 6.0;
constexpr double P2_X = 2.0;      // pickup 2 further up the field      // pickup 1 and score 2 further up the field
constexpr double B_X_ADD = 2.5;   // goal B stops further up the field
constexpr double TOGGLE_X = 57.0, TOGGLE_Y = 65.5;   // odom (after the shift) of the robot against the top-wall toggle; skills2 by hand: x 59.2 unshifted = 56.2, y 63.7
constexpr double LANE_X = 50.0;                                     // the lane to the loader corner, odom x: field y 58.4 (3.75 in from the top wall, sensor 8 in from the center) minus the start y 8.4, same start as tenth_auton
constexpr double WALL_IN = 3.75, WALL_TOL_IN = 0.5;   // left sensor to the top wall at the loader lane
constexpr double LOADER_X_ADD = 2.0;   // skills8: every matchload pickup 2 in further up the field
constexpr double LOADER_Y[3] = {0.2 + LOADER_X_ADD, 1.4 + LOADER_X_ADD, 3.2 + LOADER_X_ADD};                     // how deep the claw goes for loader pickup 1..3 (it sits deeper in the first ones)
// goal B stops from the field CAD, not the hand-pushed recording (its first two stops were 7 and 3 in short of the goal): the claw tip 7.06 in from the goal center, which is how far the
// left auton stops from goal A (verified), along the line from the lane to the goal: goal B (23.32, 46.64) -> field (29.75, 49.55) -> odom (41.15, 32.65). all three the same
constexpr double B_X[3] = {41.15, 41.15, 41.15}, B_Y[3] = {32.65 + B_X_ADD, 32.65 + B_X_ADD, 32.65 + B_X_ADD};
constexpr double B_OPEN[3] = {4.1, 5.2, 13.0}, B_CARRY[3] = {16.4, 17.2, 19.1};

// the left auton's own score (skills7: opening, lifting and closing differently from it took the pin back out). used for the first three scores
void score_tenth(double height) {
  lift::move_to(height, 800, 1.5);
  claw::open();
  claw::close();
}
// LIFT_CLEAR: after the pin is dropped the lift goes up this much before anything moves, so the claw does not drag on the goal's rim on the way back out (skills4: it got stuck)
constexpr double LIFT_CLEAR = 3.5;
void score_open(double height) {
  lift::move_to(height, 800, 1.5);
  claw::release();                                   // 1 open and wait until it is open: the pin is out of the claw
  lift::move_to(height + LIFT_CLEAR, 800, 1.0);      // 2 lift the OPEN claw up and off the pin (skills6: closing first took the pin back out with it)
  claw::close();                                     // 3 only now close, then the caller backs away
}

// the matchload trip, the same every time (skills4: the old sidestep loop zigzagged for 6 s and the pocket was entered crooked):
//   1 back to the loader's x   2 turn to face it   3 drive in, intaking (grab)   4 back out   5 turn to the goal   6 drive in and score   7 repeat
// the only extra is align::fix() once, standing still and square at the lane: it moves the ODOM to what the wall sensors say (the left one reads the top wall, 3.75 in at the lane
// when the robot is where LANE_X says), it does not move the robot. the straight drive into the pocket then comes from where the robot really is.
constexpr double LANE_Y = 16.0;   // how far up the field the robot backs to before turning toward the loader

// the garage floor slopes 5-7 deg and the robot slides sideways downhill as it drives, which the wheel odom cannot feel (skills8 arrived at the loader lane 1.3, 2.4, 3.1 in too far
// from the top wall: 0.008-0.016 in of slide per inch driven, 170 / 65 / 65 in between visits). so while it drives, every inch travelled moves the odom SLOPE_IN_PER_IN toward where it
// really ends up: toward -odom x (field -y, down the slope). the lane gap logged at each loader visit says if the number is right: gap above 3.75 after a visit = raise it.
constexpr double SLOPE_IN_PER_IN = 0.012;
volatile bool slope_on = false;
volatile double slope_total = 0;
void slope_start() {
  slope_total = 0;
  slope_on = true;
  pros::Task([] {
    double px = chassis.odom_x_get(), py = chassis.odom_y_get();
    std::uint32_t t0 = pros::millis();
    while (slope_on && pros::millis() - t0 < 60000) {
      pros::delay(20);
      double x = chassis.odom_x_get(), y = chassis.odom_y_get(), ds = std::hypot(x - px, y - py);
      if (ds < 3.0) {   // a jump (the lane reset, a wall fix) is not driving
        double c = SLOPE_IN_PER_IN * ds;
        chassis.odom_xyt_set(x - c, y, chassis.odom_theta_get());
        slope_total += c;
        x -= c;
      }
      px = x; py = y;
    }
  });
}

// left distance sensor (port 19) to the top wall, inches, median of 5. -1 if it sees nothing sensible
double lane_gap_in() {
  int r[5];
  for (int k = 0; k < 5; k++) { r[k] = align::raw_mm(2); pros::delay(25); }
  std::sort(r, r + 5);
  return (r[2] > 0 && r[2] < 300) ? r[2] / 25.4 : -1;
}

// sideways correction, because the robot cannot strafe: turn 25 deg to the side, back up d, turn square again. the shift is d * sin(25 deg)
void lane_nudge(double e_in) {   // e_in > 0: too far from the wall
  const double A = 25.0;
  chassis.pid_turn_set((180.0 + (e_in > 0 ? A : -A)) * 1_deg, 100);
  chassis.pid_wait();
  chassis.pid_drive_set(-std::fabs(e_in) / std::sin(A * M_PI / 180.0) * 1_in, 90);
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, 100);
  chassis.pid_wait();
}

void to_loader(int n) {
  lift::go_async(2.1);
  chassis.pid_odom_set({{LANE_X * 1_in, LANE_Y * 1_in}, ez::rev, 110}, true);   // 1 back to the loader's x
  chassis.pid_wait();
  chassis.pid_turn_set(180_deg, 100);                                           // 2 face the loader, fully settled
  chassis.pid_wait();
  if (std::fabs(std::remainder(180.0 - chassis.odom_theta_get(), 360.0)) > 1.0) {   // skills6 settled at 177: square to the pocket matters, one more go
    chassis.pid_turn_set(180_deg, 90);
    chassis.pid_wait();
  }
  // 3.75 in from the top wall, measured: skills8 arrived 5.1 / 6.1 / 6.8 in (the floor tilts and the odom cannot feel the sideways slide). one correction, then it is logged again
  double gap = lane_gap_in(), gap2 = -1;
  if (gap > 0 && std::fabs(gap - WALL_IN) > WALL_TOL_IN && std::fabs(gap - WALL_IN) < 6.0) {
    lane_nudge(gap - WALL_IN);
    gap2 = lane_gap_in();
    gap = gap2 > 0 ? gap2 : gap;
  }
  if (gap > 0) chassis.odom_xyt_set(LANE_X - (gap - WALL_IN), chassis.odom_y_get(), chassis.odom_theta_get());   // odom now agrees with the wall
  recorder::event("slope", slope_total, SLOPE_IN_PER_IN, 0);   // inches of slide the model has taken out so far
  recorder::event("lane", gap * 25.4, gap2 * 25.4, chassis.odom_theta_get());   // left sensor mm after the correction (3.75 in = 95 mm), the second reading (-25 = no correction), heading
  chassis.pid_odom_set({{{LANE_X * 1_in, 10 * 1_in}, ez::fwd, 100},             // 3 in, intaking
                        {{LANE_X * 1_in, LOADER_Y[n] * 1_in}, ez::fwd, 40}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
}

void to_goal_B(int n) {
  // the lift rises only once the claw is out of the pocket (y > 10): raised inside it, the claw catches the roof and the robot cannot back out (skills3)
  auton::lift_when(LANE_X, 10.0, B_CARRY[n], 2.0);
  chassis.pid_odom_set({{LANE_X * 1_in, LANE_Y * 1_in}, ez::rev, 90}, true);    // 4 back out
  chassis.pid_wait();
  chassis.pid_turn_set({B_X[n] * 1_in, B_Y[n] * 1_in}, ez::fwd, 100);           // 5 turn to the goal
  chassis.pid_wait_quick_chain();
  double dx = B_X[n] - LANE_X, dy = B_Y[n] - LANE_Y, d = std::hypot(dx, dy);
  auton::lift_when(B_X[n], B_Y[n], B_OPEN[n], 8);
  chassis.pid_odom_set({{{(B_X[n] - 8 * dx / d) * 1_in, (B_Y[n] - 8 * dy / d) * 1_in}, ez::fwd, 110},   // 6 drive in and score
                        {{B_X[n] * 1_in, B_Y[n] * 1_in}, ez::fwd, 70}}, true);
  chassis.pid_wait();
}
}  // namespace

void skills_auton() {
  align::start();
  auton::tight_stops(true);
  chassis.pid_turn_chain_constant_set(3_deg);
  auton::flip_toggles();   // waits until the toggles are the color picked in the auton list
  claw::grab(50);
  claw::keep_closing();
  recorder::event("tilt", chassis.imu->get_pitch(), chassis.imu->get_roll(), chassis.odom_theta_get());   // floor slope at the start (deg): pitch = nose up, roll = right side down. the garage floor is tilted
  recorder::event("build", (__DATE__[4] == ' ' ? 0 : __DATE__[4] - '0') * 10 + (__DATE__[5] - '0'), (__TIME__[0] - '0') * 1000 + (__TIME__[1] - '0') * 100 + (__TIME__[3] - '0') * 10 + (__TIME__[4] - '0'));   // day of month, hhmm: which build this run is
  auton::lift_when(0, 0, 9.5);
  // the first three scores are the left 3-pin auton (tenth_auton), point for point: goal A, pin 2 (23,23), goal A, pin 3 (47,47), goal A from the north.
  // skills2 was hand pushed and its pin pickups were 5-8 in off the pins (skills3 missed pin 2), so the verified points are used instead.
  chassis.pid_odom_set({{-0.1_in, 16_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({7.9_in, 15.9_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(5.4, 15.9, 4.2);
  chassis.pid_odom_set({{7.9_in, 15.9_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  align::fix();
  score_tenth(4.2);
  chassis.pid_odom_set({{-6.4_in, 15.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();
  chassis.pid_turn_set(44_deg, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(-3.6, 17.5, 2);
  chassis.pid_odom_set({{{8.3_in, (30.9 + P1_X) * 1_in}, ez::fwd, 100},
                        {{13.3_in, (37.1 + P1_X) * 1_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
  chassis.pid_turn_set({14.34_in, (22.78 + P1_X) * 1_in}, ez::fwd, 100);
  lift::go_async(14.2);
  chassis.pid_wait_quick_chain();
  auton::lift_when(14.1, 25.3 + P1_X, 5.4);
  chassis.pid_odom_set({{{13.7_in, (30.8 + P1_X) * 1_in}, ez::fwd, 100},
                        {{14.34_in, (22.78 + P1_X) * 1_in}, ez::fwd, 70}}, true);
  chassis.pid_wait();
  score_tenth(5.4);
  chassis.pid_odom_set({{14.8_in, 40.5_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  auton::lift_when(14.8, 41.2, 2);
  chassis.pid_turn_set({31.1_in, (23.5 + P2_X) * 1_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{{31.1_in, (23.5 + P2_X) * 1_in}, ez::fwd, 110},
                        {{36.5_in, (17.7 + P2_X) * 1_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);
  claw::keep_closing();
  auton::lift_when(36.5, 17.6 + P2_X, 23.9, 5.0);   // radius 5: a pickup that stops 3 in short must still fire it (skills7: it never fired, then went off while driving to the loader and the lift went to max)
  chassis.pid_turn_set({21.97_in, 16.28_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  auton::lift_when(24.5, 16.5, 15);
  chassis.pid_odom_set({{{29.9_in, 17.1_in}, ez::fwd, 100},
                        {{21.97_in, 16.28_in}, ez::fwd, 70}}, true);
  chassis.pid_wait();
  align::fix();
  score_tenth(15);
  // the first three scores are the left auton's own verified points, so they run unshifted (skills6: shifted they were far off). from here on the points were made for this
  // routine and every stop came up ~3 in short in odom x (skills4), so the odom moves 3 in back: every later target is reached 3 in further.
  chassis.odom_xyt_set(chassis.odom_x_get() - SKILLS_X_SHIFT, chassis.odom_y_get(), chassis.odom_theta_get());
  slope_start();   // from here the odom takes the downhill slide out (the opening's points were tuned on the robot with it left in)
  auton::lift_when_cancel();   // any lift trigger of the opening that never fired is dropped: left armed it fires later, wherever the robot is passing
  auton::fast_stops();
  // matchload 1 -> B1, 2 -> B2, 3 -> B3
  to_loader(0);
  to_goal_B(0);
  score_open(B_OPEN[0]);
  to_loader(1);
  to_goal_B(1);
  score_open(B_OPEN[1]);
  to_loader(2);
  to_goal_B(2);
  lift::move_to(B_OPEN[2], 800, 1.5);
  claw::release();   // the claw stays open from here
  lift::go_async(B_OPEN[2] + LIFT_CLEAR);   // up and off the pin before backing out
  auton::lift_when(45.5, 24.0, 2.3, 3.0);   // down again once it is back out of the goal
  // finish: back out, up the lane, along the top wall, down the middle line (claw open, lift low, as recorded)
  chassis.pid_odom_set({{49.6_in, 17.0_in}, ez::rev, 110}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(0_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{50.0_in, TOGGLE_Y * 1_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(270_deg, 100);   // -90: the back (the toggle motors) square to the wall
  chassis.pid_wait();
  chassis.pid_drive_set(-(TOGGLE_X - chassis.odom_x_get()) * 1_in, 60);   // straight back with the heading held at 270 (skills8: driving to a point steered it to 262). the wall stops it
  chassis.pid_wait();
  recorder::event("toggle", align::raw_mm(0), chassis.odom_x_get() * 10, chassis.odom_theta_get());   // back sensor mm, odom x, heading when the flip starts
  auton::flip_toggles(2500);   // to the alliance color (red): runs until the color sensor sees it
  recorder::event("togcol", toggles::hue_left(), toggles::hue_right(), toggles::prox_left() * 1000.0 + toggles::prox_right());   // what the color sensors saw: hue left, hue right, prox left*1000 + right (red = hue under 20 or over 345, prox over 100)
  slope_on = false;
  chassis.pid_odom_set({{8.3_in, 62.0_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
}

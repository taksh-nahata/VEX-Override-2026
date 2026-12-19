#include "main.h"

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
  lift::go_to_height(2);
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_odom_set({{8.5_in, 12_in, 90_deg}, ez::fwd, 90}, true);
  lift::go_async(9.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  lift::move_to(5.5, 800, 1.5);
  claw::open();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{0_in, 12_in}, ez::rev, 45}, true);
  lift::go_async(1.65);   // starts the lift, the drive doesn't wait for it
  claw::close();
  chassis.pid_wait();
  chassis.pid_turn_set(31_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{12.5_in, 29.5_in}, ez::fwd, 60}, true);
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

// made by tools/path_to_auton.py from a 21 s recording on 12-12 (start about 66.9, 11 facing left). check every number on the robot
void first_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  // pickup: no single field element found ahead of the claw, kept as recorded
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  // score: no single field element found ahead of the claw, kept as recorded
  chassis.pid_odom_set({{{1_in, 9.5_in}, ez::fwd, 100},
                        {{10_in, 13_in, 93_deg}, ez::fwd, 90}}, true);
  auton::lift_after(4, 6.5);   // raises once it is cruising
  chassis.pid_wait();
  lift::move_to(4, 800, 1.5);
  claw::open();
  // pickup: no single field element found ahead of the claw, kept as recorded
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{-4.5_in, 13.5_in}, ez::rev, 100},
                        {{-10.5_in, 13.5_in}, ez::rev, 45}}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_odom_set({{{0_in, 17.5_in}, ez::fwd, 100},
                        {{12.5_in, 31_in}, ez::fwd, 100}}, true);
  lift::go_async(1.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  // score: no single field element found ahead of the claw, kept as recorded
  chassis.pid_odom_set({{-6.5_in, 11_in}, ez::rev, 100}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_odom_set({{9.5_in, 13.5_in, 92_deg}, ez::fwd, 90}, true);
  auton::lift_after(4, 11.5);   // raises once it is cruising
  chassis.pid_wait();
  lift::move_to(5.5, 800, 1.5);
  claw::open();
}

// made by tools/path_to_auton.py from a 38 s recording on 12-12, moved onto the path drawn on path.jerryio.com (start 61.95, 8.25 facing left, measured: 8.25 in from the right wall to the middle of the drivetrain side, 15 in up from the toggle; flips the toggle first, then 3 scores and 2 pickups). check every number on the robot
void second_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  chassis.pid_odom_set({{{1_in, 9.5_in}, ez::fwd, 100},
                        {{8.5_in, 15.5_in, 84_deg}, ez::fwd, 90}}, true);
  auton::lift_after(4, 10.5);   // raises once it is cruising
  chassis.pid_wait();
  lift::move_to(3.5, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{-6.5_in, 15.5_in}, ez::rev, 90}, true);
  lift::go_async(2);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set({4_in, 23.5_in}, ez::fwd, 100);
  chassis.pid_wait_quick_chain();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{4_in, 23.5_in}, ez::fwd, 110},
                        {{11.5_in, 34_in}, ez::fwd, 110},
                        {{15_in, 39_in}, ez::fwd, 45}}, true);
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(71_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{{12_in, 36.5_in}, ez::fwd, 100},
                        {{14.5_in, 19_in, -178_deg}, ez::fwd, 90}}, true);
  auton::lift_after(4, 20);   // raises once it is cruising
  chassis.pid_wait();
  lift::move_to(4.5, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{20_in, 32.5_in, 180_deg}, ez::rev, 90}, true);
  chassis.pid_wait();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{26_in, 21_in}, ez::fwd, 100},
                        {{32.5_in, 18_in}, ez::fwd, 100},
                        {{38_in, 15.5_in, 122_deg}, ez::fwd, 45}}, true);
  lift::go_async(1.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(168_deg, 100);
  chassis.pid_wait_quick_chain();
  chassis.pid_odom_set({{22.5_in, 15.5_in, -87_deg}, ez::fwd, 90}, true);
  auton::lift_after(4, 18);   // raises once it is cruising
  auton::lift_after(4, 20.5);   // raises once it is cruising
  chassis.pid_wait();
  lift::move_to(14, 800, 1.5);
  claw::open();
}

// made by tools/path_to_auton.py from a 43.6 s recording, 7 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// no wall sensor data in the recording
// register it in auton_options (main.cpp):  {"third_auton", third_auton, toggles::BLUE, {62.3, 6.0, 270.0}},   // the wall sensors line the robot up with this
void third_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_odom_set({{{-4.7_in, 10.4_in}, ez::fwd, 100},
                        {{3.4_in, 16.5_in}, ez::fwd, 100},
                        {{9.3_in, 13.1_in, 89_deg}, ez::fwd, 90}}, true);
  auton::lift_after(4, 8.3);   // raises once it is cruising
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.3, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{-2.7_in, 12.8_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{-6.9_in, 12.6_in}, ez::rev, 80}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_turn_set(58_deg, 100);   // it starts this drive 30 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{4.4_in, 14.9_in}, ez::fwd, 110},
                        {{13.2_in, 29.2_in}, ez::fwd, 110},
                        {{16.6_in, 34.3_in}, ez::fwd, 45}}, true);
  lift::go_async(1.8);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_turn_set(162_deg, 100);
  lift::go_async(12.6);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_odom_set({{19.3_in, 22.8_in, -175_deg}, ez::fwd, 90}, true);
  chassis.pid_wait();
  lift::move_to(6.7, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{20.2_in, 30.7_in}, ez::rev, 80}, true);
  chassis.pid_wait();
}

// made by tools/path_to_auton.py from a 59.2 s recording, 9 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// start measured with the wall sensors: 0.2 in and +0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"fourth_auton", fourth_auton, toggles::BLUE, {62.4, 11.1, 270.0}},   // the wall sensors line the robot up with this
void fourth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  chassis.pid_odom_set({{{-3.7_in, 12.1_in}, ez::fwd, 90},
                        {{2.1_in, 17_in}, ez::fwd, 90},
                        {{9.4_in, 13.2_in, 86_deg}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_odom_set({{3_in, 12.6_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_turn_set(31_deg, 100);
  chassis.pid_wait();
  claw::close();  // pulls in while it drives to the pickup
  claw::grab(50);  // waits until it has it
  claw::keep_closing();
  chassis.pid_odom_set({{12.9_in, 31.8_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{14.5_in, 35.1_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  chassis.pid_turn_set({16.9_in, 35.6_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{16.9_in, 35.6_in}, ez::fwd, 80},
                        {{18.5_in, 32.5_in}, ez::fwd, 80}}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(173_deg, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{19.1_in, 24.3_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{18.7_in, 29.1_in}, ez::rev, 80}, true);
  chassis.pid_wait();
}

// made by tools/path_to_auton.py from a 69.6 s recording, 11 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 14.4 s: odom says field (50.3, -19.6), the walls say (47.5, -19.6): odom off by -2.8, +0.0 in (right, left used)
// mark 2 at 28.4 s: odom says field (25.2, -29.6), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 38.2 s: odom says field (40.6, -30.2), the wall sensors had no usable reading there (nothing within 20 in)
// mark 4 at 49.2 s: odom says field (50.2, -53.2), the walls say (51.9, -53.2): odom off by +1.7, +0.0 in (back used)
// mark 5 at 61.3 s: odom says field (50.5, -38.9), the walls say (47.4, -38.9): odom off by -3.1, +0.0 in (right used)
// landmarks: kp1: walls, moved 2.8 in; kp9: walls, moved 3.1 in
// start measured with the wall sensors: 1.9 in and -0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"eleventh_auton", eleventh_auton, toggles::BLUE, {62.1, -10.3, 270.0}},   // the wall sensors line the robot up with this
void eleventh_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 1: the robot's footprint is 5.6 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 8.7);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(-30_deg, 100);   // it starts this drive 30 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{-2.8_in, 4.9_in}, ez::fwd, 90},
                        {{-1.1_in, 13.9_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-9.1_in, 14.6_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-9.1_in, 14.6_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{5.7_in, 13.7_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-51_deg, 100);
  chassis.pid_wait();
  lift::move_to(2.7, 800, 1.5);
  chassis.pid_odom_set({{{-7.4_in, 27.5_in}, ez::fwd, 100},
                        {{-13.1_in, 33.1_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_odom_set({{{-15.1_in, 35.4_in}, ez::fwd, 80},
                        {{-19.3_in, 39.8_in}, ez::fwd, 80}}, true);
  chassis.pid_wait();
  claw::open();
  // key point 5: the robot's footprint is 1.2 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(-19.4, 39.9, 19);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set({-20.3_in, 32.4_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{-20.3_in, 32.4_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-19.9_in, 24.4_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-19.9_in, 24.4_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(4.3, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{-20.5_in, 37.4_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-138_deg, 100);
  chassis.pid_wait();
  lift::move_to(2.7, 800, 1.5);
  chassis.pid_odom_set({{{-37_in, 20.3_in}, ez::fwd, 110},
                        {{-42.9_in, 14.9_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  claw::open();
  chassis.pid_turn_set(95_deg, 100);
  lift::go_async(16.8);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_odom_set({{-36.7_in, 13.9_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-28.7_in, 14.6_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-28.7_in, 14.6_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(9.1, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{-39.9_in, 14_in}, ez::rev, 90}, true);
  chassis.pid_wait();
}

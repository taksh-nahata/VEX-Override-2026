// made by tools/path_to_auton.py from a 54.4 s recording, 8 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 16.5 s: odom says field (50.9, -20.0), the walls say (47.1, -20.0): odom off by -3.7, +0.0 in (left used)
// mark 2 at 39.0 s: odom says field (61.0, -19.3), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 47.5 s: odom says field (63.1, -11.5), the walls say (57.7, -11.5): odom off by -5.3, +0.0 in (back, left used)
// landmarks: kp1: neutral goal 5.8in, moved 5.0 in; kp4: pin at (68.63, -23.32), moved 5.6 in; kp6: neutral goal 5.8in, moved 5.6 in; kp7: walls, moved 5.5 in
// start measured with the wall sensors: 0.1 in and +0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"eleventh_auton", eleventh_auton, toggles::BLUE, {62.2, -10.4, 270.0}},   // the wall sensors line the robot up with this
void eleventh_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 1: the robot's footprint is 4.7 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 10);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{{5.9_in, 19.5_in}, ez::fwd, 100},
                        {{2_in, 13.8_in}, ez::fwd, 100}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-5.9_in, 14.7_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-5.9_in, 14.7_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.7, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{4.4_in, 10.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 3 (2.4, 7.3) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(2.2, 7.2, 2);   // the lift started moving at this spot in the recording
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_turn_set(-124_deg, 100);   // it starts this drive 42 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{-7.2_in, 2.4_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-11.5_in, -4.3_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-11.5_in, -4.3_in}, ez::fwd, 35}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  chassis.pid_turn_set(-152_deg, 100);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 5: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(-11.5, -4.3, 5.9);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(-125_deg, 100);   // it starts this drive 26 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{-2.7_in, 2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-52_deg, 100);
  chassis.pid_wait();
  // key point 6: the robot's footprint is 5.5 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 6: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(-2.7, 2, 13.5);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(43_deg, 100);   // it starts this drive 95 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{6.9_in, 12.2_in}, ez::fwd, 100},
                        {{-0.6_in, 6.9_in}, ez::fwd, 100}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-7.1_in, 11.5_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-7.1_in, 11.5_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(5.5, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{-1.1_in, 4.6_in}, ez::rev, 80}, true);
  chassis.pid_wait();
}

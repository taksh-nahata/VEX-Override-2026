// made by tools/path_to_auton.py from a 72.6 s recording, 13 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 19.9 s: odom says field (51.3, -19.6), the walls say (48.1, -19.6): odom off by -3.2, +0.0 in (right, left used)
// mark 2 at 31.3 s: odom says field (28.5, -28.7), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 41.2 s: odom says field (41.9, -29.3), the wall sensors had no usable reading there (nothing within 20 in)
// mark 4 at 52.5 s: odom says field (51.6, -53.2), the walls say (51.6, -51.4): odom off by +0.0, +1.8 in (back, right used)
// mark 5 at 61.8 s: odom says field (51.4, -37.4), the walls say (48.0, -37.4): odom off by -3.4, +0.0 in (right used)
// landmarks: kp1: walls, moved 3.2 in; kp11: walls, moved 3.4 in
// start measured with the wall sensors: 2.0 in and -0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"eleventh_auton", eleventh_auton, toggles::BLUE, {62.4, -10.4, 270.0}},   // the wall sensors line the robot up with this
void eleventh_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 1: the robot's footprint is 5.6 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 7.6);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(-34_deg, 100);   // it starts this drive 34 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{-2.8_in, 4.2_in}, ez::fwd, 90},
                        {{-1.3_in, 13.6_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-9.3_in, 14.3_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-9.3_in, 14.3_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{4.6_in, 12.6_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 3 (5.3, 12.6) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 4 (-14.4, 32.9) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 5: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(2.4, 15.4, 2);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set({-5.4_in, 26.3_in}, ez::fwd, 100);
  chassis.pid_wait();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{-5.4_in, 26.3_in}, ez::fwd, 100},
                        {{-12.9_in, 31.3_in}, ez::fwd, 100}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-18.3_in, 37.2_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-18.3_in, 37.2_in}, ez::fwd, 35}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_turn_set(-177_deg, 100);
  lift::go_async(18.4);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  // key point 7: the robot's footprint is 2.0 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 7: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  chassis.pid_odom_set({{-19.3_in, 31.9_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-18.9_in, 23.9_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-18.9_in, 23.9_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(6.1, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{-18.5_in, 39.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-142_deg, 100);
  chassis.pid_wait();
  lift::move_to(2.1, 800, 1.5);
  chassis.pid_odom_set({{{-37.2_in, 19.9_in}, ez::fwd, 110},
                        {{-42.8_in, 14.2_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_turn_set(94_deg, 100);
  lift::go_async(19.6);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_odom_set({{-35_in, 13.3_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-27.1_in, 14.4_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-27.1_in, 14.4_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(9.6, 800, 1.5);
  claw::open();
  auton::lift_when(-37.4, 12.8, 3.5);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{-36_in, 13.8_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(48_deg, 100);
  chassis.pid_wait();
}

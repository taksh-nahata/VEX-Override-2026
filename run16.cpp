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

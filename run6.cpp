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

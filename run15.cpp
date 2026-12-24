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
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::open();
  chassis.pid_odom_set({{14.5_in, 30.8_in}, ez::rev, 80}, true);
  chassis.pid_wait();
}

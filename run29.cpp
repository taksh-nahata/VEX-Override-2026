// made by tools/path_to_auton.py from a 68.2 s recording, 11 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 15.7 s: odom says field (50.0, -19.8), the walls say (47.5, -19.8): odom off by -2.5, +0.0 in (left used)
// mark 2 at 27.3 s: odom says field (26.4, -29.7), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 37.6 s: odom says field (39.5, -30.2), the wall sensors had no usable reading there (nothing within 20 in)
// mark 4 at 52.7 s: odom says field (49.3, -52.6), the walls say (50.5, -52.6): odom off by +1.3, +0.0 in (back used)
// mark 5 at 63.8 s: odom says field (48.9, -39.3), the walls say (47.0, -39.3): odom off by -1.9, +0.0 in (right used)
// landmarks: kp1: walls, moved 2.5 in; kp10: walls, moved 1.9 in
// start measured with the wall sensors: 1.9 in and -0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"eleventh_auton", eleventh_auton, toggles::BLUE, {62.0, -10.2, 270.0}},   // the wall sensors line the robot up with this
void eleventh_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 1: the robot's footprint is 5.6 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 9.6);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(-32_deg, 100);   // it starts this drive 32 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{-2.9_in, 4.6_in}, ez::fwd, 90},
                        {{-1.6_in, 14_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-9.6_in, 14.5_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-9.6_in, 14.5_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{4_in, 13.2_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(-51_deg, 100);
  chassis.pid_wait();
  // key point 3: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0.2, 16.9, 2);   // the lift started moving at this spot in the recording
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{-3.7_in, 24.4_in}, ez::fwd, 100},
                        {{-11.5_in, 30_in}, ez::fwd, 100}}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-14.4_in, 32.8_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-14.4_in, 32.8_in}, ez::fwd, 35}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_odom_set({{{-16.8_in, 35_in}, ez::fwd, 80},
                        {{-19.5_in, 37.9_in}, ez::fwd, 80}}, true);
  chassis.pid_wait();
  claw::open();
  chassis.pid_turn_set(-175_deg, 100);
  lift::go_async(20.6);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  // key point 6: the robot's footprint is 0.8 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  chassis.pid_odom_set({{-20.4_in, 32.6_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({-20_in, 24.6_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{-20_in, 24.6_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  auton::lift_when(-20.2, 32.6, 2.6);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{-20.2_in, 38.4_in}, ez::rev, 90}, true);
  chassis.pid_wait_quick_chain();
  chassis.pid_turn_set(-139_deg, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{-32.4_in, 25_in}, ez::fwd, 100},
                        {{-38.1_in, 19.4_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_odom_set({{{-39.7_in, 17.6_in}, ez::fwd, 80},
                        {{-42.4_in, 14.7_in}, ez::fwd, 80}}, true);
  chassis.pid_wait();
  claw::open();
  auton::lift_when(-42.4, 14.7, 18.9);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({-37_in, 14.5_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{-37_in, 14.5_in}, ez::fwd, 90},
                        {{-29_in, 15_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  lift::move_to(8.5, 800, 1.5);
  claw::open();
}

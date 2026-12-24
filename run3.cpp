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
  auton::lift_when(0_in, 0.1_in, 10.2);   // the lift was already going up when it left the stop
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
  auton::lift_when(15.6_in, 32.2_in, 15.5);   // the lift was already going up when it left the stop
  chassis.pid_turn_set(65_deg, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{17.3_in, 29.2_in}, ez::fwd, 100},
                        {{15.1_in, 24.6_in}, ez::fwd, 100},
                        {{16.8_in, 15_in, 175_deg}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  lift::move_to(6.3, 800, 1.5);
  claw::open();
}

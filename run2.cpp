// made by tools/path_to_auton.py from a 43.2 s recording, 9 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// start measured with the wall sensors: 0.0 in and +0.0 deg from the one you gave (readings agree within 1.49 in)
// register it in auton_options (main.cpp):  {"fourth_auton", fourth_auton, toggles::BLUE, {62.2, 8.3, 270.0}},   // the wall sensors line the robot up with this
void fourth_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  // key point 1: the robot's footprint is 2.9 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(0_in, 0.5_in, 8);   // the lift was already going up when it left the stop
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
  auton::lift_when(14.4_in, 30_in, 20.4);   // the lift was already going up when it left the stop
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

// made by tools/path_to_auton.py from a 224.9 s recording, 52 key points. check every number on the robot
// 1 run(s) averaged; nothing snapped to the field (off: the claw position is not measured yet; --snap turns it on)
// mark 1 at 14.1 s: odom says field (50.6, 19.1), the walls say (51.6, 19.1): odom off by +1.0, +0.0 in (right, left used)
// mark 2 at 25.4 s: odom says field (23.7, 28.7), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 33.6 s: odom says field (36.1, 28.7), the wall sensors had no usable reading there (nothing within 20 in)
// mark 4 at 48.3 s: odom says field (44.3, 50.7), the wall sensors had no usable reading there (nothing within 20 in)
// mark 5 at 58.6 s: odom says field (43.3, 38.9), the walls say (46.2, 38.9): odom off by +2.9, +0.0 in (right, left used)
// mark 6 at 76.6 s: odom says field (55.1, 65.7), the walls say (55.1, 58.7): odom off by +0.0, -7.0 in (right, left used)
// mark 7 at 90.0 s: odom says field (43.7, 39.8), the walls say (46.7, 39.8): odom off by +3.0, +0.0 in (right, left used)
// mark 8 at 103.2 s: odom says field (56.0, 67.8), the walls say (56.0, 58.9): odom off by +0.0, -8.9 in (left used)
// mark 9 at 113.7 s: odom says field (31.8, 60.3), the walls say (31.8, 50.1): odom off by +0.0, -10.2 in (right used)
// mark 10 at 130.2 s: odom says field (59.3, 65.7), the walls say (59.3, 55.8): odom off by +0.0, -9.9 in (back, left used)
// mark 11 at 142.5 s: odom says field (32.3, 61.8), the wall sensors had no usable reading there (nothing within 20 in)
// mark 12 at 154.6 s: odom says field (59.5, 68.9), the wall sensors had no usable reading there (nothing within 20 in)
// mark 13 at 166.6 s: odom says field (35.1, 60.9), the wall sensors had no usable reading there (nothing within 20 in)
// mark 14 at 179.4 s: odom says field (61.4, 69.2), the wall sensors had no usable reading there (nothing within 20 in)
// mark 15 at 193.3 s: odom says field (33.4, 61.5), the wall sensors had no usable reading there (nothing within 20 in)
// landmarks: kp1: walls, moved 1.0 in; kp10: walls, moved 2.9 in; kp15: walls, moved 7.0 in; kp19: walls, moved 3.0 in; kp22: walls, moved 8.9 in; kp29: walls, moved 9.9 in
// start measured with the wall sensors: 2.0 in and +0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"skills_auton", skills_auton, toggles::BLUE, {62.4, 10.4, 270.0}},   // the wall sensors line the robot up with this
void skills_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 1: the robot's footprint is 3.4 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 1: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(0, 0, 11.3);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{1.4_in, 7.4_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({8.7_in, 10.8_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{8.7_in, 10.8_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(4.5, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{3.4_in, 7.9_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  // key point 3: the robot's footprint is 4.3 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 3: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  chassis.pid_odom_set({{-1.3_in, 5.5_in}, ez::rev, 80}, true);
  chassis.pid_wait();   // it changes direction here: a full stop
  chassis.pid_turn_set(-13_deg, 100);   // it starts this drive 76 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{-3.4_in, 14.6_in}, ez::fwd, 100},
                        {{5.8_in, 15.4_in, 33_deg}, ez::fwd, 100}}, true);
  chassis.pid_wait_quick_chain();
  auton::lift_when(7.4, 17.8, 2.1);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{{14.6_in, 30_in}, ez::fwd, 100},
                        {{18.3_in, 37_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  claw::open();
  // key point 5: the robot's footprint is 1.7 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 5: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(18.3, 37, 18.6);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({18.3_in, 32.4_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{18.3_in, 32.4_in}, ez::fwd, 90},
                        {{18.3_in, 24.4_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  // key point 6: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_turn_set(-159_deg, 100);   // it starts this drive 21 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{20.9_in, 31.2_in}, ez::rev, 90},
                        {{21_in, 31.5_in}, ez::rev, 35},
                        {{17.8_in, 38.4_in}, ez::rev, 35}}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(139_deg, 100);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  lift::move_to(2.1, 800, 1.5);
  chassis.pid_odom_set({{35.9_in, 20.3_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{{37.6_in, 18.5_in}, ez::fwd, 80},
                        {{40.3_in, 15.6_in}, ez::fwd, 80}}, true);
  chassis.pid_wait();
  claw::open();
  chassis.pid_turn_set(-115_deg, 100);
  lift::go_async(20.3);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_turn_set({36.6_in, 16.8_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{36.6_in, 16.8_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({28.6_in, 16.2_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{28.6_in, 16.2_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(10.8, 800, 1.5);
  claw::open();
  // key point 11 (32.4, 17.0) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 12 (40.2, 17.6) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{43_in, 17.5_in}, ez::rev, 100},
                        {{51_in, 18.2_in}, ez::rev, 35}}, true);
  lift::go_async(2.1);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(10.8);
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  chassis.pid_turn_set(-178_deg, 100);
  lift::go_async(9.2);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(2.3, 800, 1.5);
  // key point 15: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  chassis.pid_odom_set({{48.1_in, 15_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({48.4_in, 7_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{48.4_in, 7_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  chassis.pid_odom_set({{50.3_in, 18.8_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 17 (51.9, 18.1) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set(-93_deg, 100);
  lift::go_async(18.9);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 19: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  auton::lift_when(51.8, 16.8, 30);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{37.5_in, 16_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({29.5_in, 15.7_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{29.5_in, 15.7_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(18.3, 800, 1.5);
  claw::open();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{43_in, 16.4_in}, ez::rev, 100},
                        {{51_in, 16.9_in}, ez::rev, 35}}, true);
  lift::go_async(3.9);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_turn_set(-166_deg, 100);   // it starts this drive 21 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{48_in, 14.5_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({48.5_in, 6.5_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{48.5_in, 6.5_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  // key point 23 (46.4, 15.1) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(48.1, 14.7, 11.1);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set(-16_deg, 100);   // it starts this drive 167 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{43.6_in, 23.1_in}, ez::fwd, 100},
                        {{40.7_in, 30.5_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{43_in, 23.7_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 26 (42.3, 22.8) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 27 (42.2, 22.4) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set({42.7_in, 16.1_in}, ez::fwd, 100);
  chassis.pid_wait();
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{42.7_in, 16.1_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({44.4_in, 8.3_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{44.4_in, 8.3_in}, ez::fwd, 35}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  lift::move_to(2, 800, 1.5);
  chassis.pid_odom_set({{45.4_in, 3.2_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  // key point 30 (46.9, 10.0) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 31 (45.6, 11.9) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 32: the robot's footprint is 0.7 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(46.8, 10, 13.8);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set(-7_deg, 100);   // it starts this drive 173 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{42.9_in, 22.3_in}, ez::fwd, 100},
                        {{41.5_in, 30.1_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  // key point 33: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{44.4_in, 26.8_in}, ez::rev, 35},
                        {{43.4_in, 22.5_in}, ez::rev, 35}}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(176_deg, 100);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  lift::move_to(2, 800, 1.5);
  chassis.pid_odom_set({{{46.5_in, 10.8_in}, ez::fwd, 100},
                        {{48.5_in, 3.1_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  chassis.pid_odom_set({{46.2_in, 12.4_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_turn_set(2_deg, 100);
  lift::go_async(20.1);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_turn_set({43.1_in, 19.7_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{43.1_in, 19.7_in}, ez::fwd, 90},
                        {{40.6_in, 27.2_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(12, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{43_in, 21.1_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 39 (42.4, 20.9) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set(167_deg, 100);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(2.2, 800, 1.5);
  chassis.pid_odom_set({{{46_in, 8.7_in}, ez::fwd, 100},
                        {{48.8_in, 1.2_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  claw::open();
  chassis.pid_odom_set({{45.9_in, 8.6_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 43 (46.3, 9.1) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 44 (45.7, 10.5) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  auton::lift_when(45.9, 8.6, 24.1);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set({42.6_in, 22.3_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{42.6_in, 22.3_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_odom_set({{41.6_in, 25_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({41.2_in, 28.9_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{41.2_in, 28.9_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(17.6, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{42.2_in, 22.8_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 48 (41.5, 22.8) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set(157_deg, 100);
  claw::close();  // pulls in while it drives to the pickup
  lift::go_async(3.9);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 50: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  chassis.pid_odom_set({{47.5_in, 8.6_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{49.9_in, 4.2_in}, ez::fwd, 80}, true);
  chassis.pid_wait();
}

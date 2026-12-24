// made by tools/path_to_auton.py from a 223.9 s recording, 45 key points. check every number on the robot
// 1 run(s) averaged; snapped 7 of 14 pickup/score points to the field layout (claw reach 2.6 in at pins, 7.1 in at goals)
// mark 1 at 13.2 s: odom says field (49.3, 20.4), the walls say (47.0, 20.4): odom off by -2.2, +0.0 in (right, left used)
// mark 2 at 30.6 s: odom says field (26.8, 29.3), the wall sensors had no usable reading there (nothing within 20 in)
// mark 3 at 41.9 s: odom says field (42.4, 28.2), the wall sensors had no usable reading there (nothing within 20 in)
// mark 4 at 55.9 s: odom says field (51.1, 51.6), the walls say (51.1, 53.0): odom off by +0.0, +1.4 in (back used)
// mark 5 at 68.2 s: odom says field (51.0, 37.4), the walls say (46.9, 37.4): odom off by -4.1, +0.0 in (right, left used)
// mark 6 at 98.7 s: odom says field (62.2, 64.5), the walls say (62.2, 58.4): odom off by +0.0, -6.1 in (left used)
// mark 7 at 120.3 s: odom says field (36.8, 57.7), the walls say (36.8, 49.1): odom off by +0.0, -8.7 in (right used)
// mark 8 at 134.7 s: odom says field (61.0, 66.0), the walls say (61.0, 59.1): odom off by +0.0, -6.9 in (left used)
// mark 9 at 151.7 s: odom says field (32.8, 58.4), the wall sensors had no usable reading there (nothing within 20 in)
// mark 10 at 167.0 s: odom says field (59.2, 66.3), the walls say (59.2, 59.5): odom off by +0.0, -6.8 in (back, left used)
// mark 11 at 184.7 s: odom says field (29.8, 58.9), the wall sensors had no usable reading there (nothing within 20 in)
// landmarks: kp2: blue alliance goal 3.25in, moved 4.7 in; kp6: blue alliance goal 3.25in, moved 12.3 in; kp8: blue alliance goal 3.25in, moved 5.6 in; kp11: no pin/goal within 14 in of the claw tip (blue alliance goal 3.25in, 36 in), left as recorded; kp14: blue alliance goal 3.25in, moved 8.4 in; kp15: pin at (46.64, 46.64), moved 15.8 in; kp18: no pin/goal within 14 in of the claw tip (blue alliance goal 3.25in, 48 in): the walls measured the drift, moved 6.1 in; kp22: blue alliance goal 3.25in, moved 10.6 in; kp24: no pin/goal within 14 in of the claw tip (pin at (46.64, 46.64), 23 in), left as recorded; kp25: no pin/goal within 14 in of the claw tip (blue alliance goal 3.25in, 48 in): the walls measured the drift, moved 6.9 in; kp29: blue alliance goal 3.25in, moved 9.5 in; kp31: no pin/goal within 14 in of the claw tip (pin at (46.64, 46.64), 22 in), left as recorded; kp32: no pin/goal within 14 in of the claw tip (blue alliance goal 3.25in, 48 in): the walls measured the drift, moved 6.8 in; kp36: blue alliance goal 3.25in, moved 9.4 in
// start measured with the wall sensors: 0.0 in and -0.0 deg from the one you gave (readings agree within 0.00 in)
// register it in auton_options (main.cpp):  {"skills_auton", skills_auton, toggles::BLUE, {62.4, 10.4, 270.0}},   // the wall sensors line the robot up with this
void skills_auton() {
  align::start();  // starting pose: shifts the odom by what the wall sensors measure off the start in the list, or 0, 0, 0 without them
  auton::tight_stops(true);  // odom moves quit within 0.25 in (small exit) / 0.75 in (big exit) instead of 1 / 3 in
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  claw::grab(50);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  auton::lift_when(-0.5, 3.8, 9.8);   // the lift started moving at this spot in the recording
  auton::lift_when(0, 0, 7.4);   // the lift was already going up when it left the stop
  chassis.pid_odom_set({{-2_in, 13.2_in}, ez::fwd, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // score: blue alliance goal 3.25in at (46.64, 23.32), claw reaches 7.1 in, moved 0.0 in to line up
  chassis.pid_turn_set(75_deg, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{-0.2_in, 15.1_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({5.8_in, 15.4_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{5.8_in, 15.4_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{-1.3_in, 13.8_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 4 (-1.1, 12.6) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 5: the robot's footprint is 1.3 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  // key point 5: the straight drive would sweep the robot through a goal (robot CAD outline), so it goes around it
  chassis.pid_turn_set(112_deg, 100);   // it starts this drive 25 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{{0_in, 11.1_in}, ez::fwd, 80},
                        {{2.8_in, 12_in, 51_deg}, ez::fwd, 80}}, true);
  chassis.pid_wait();
  // pickup: no single field element found ahead of the claw, kept as recorded
  // key point 6: the robot's footprint is 1.0 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(4.2, 12.9, 2);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{{25.4_in, 28.6_in}, ez::fwd, 110},
                        {{31.1_in, 34.2_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  claw::open();
  auton::lift_when(31.1, 34.2, 16.9);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({20.4_in, 36.1_in}, ez::rev, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{20.4_in, 36.1_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  // score: blue alliance goal 3.25in at (46.64, 23.32), claw reaches 7.1 in, moved 0.0 in to line up
  chassis.pid_turn_set(-125_deg, 100);   // it starts this drive 62 deg off its heading: turns first
  chassis.pid_wait();
  chassis.pid_odom_set({{12.9_in, 30.8_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({12.9_in, 22.8_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{12.9_in, 22.8_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(4.3, 800, 1.5);
  claw::open();
  claw::close();   // closes once the open is done and it has backed away from the goal: the claw runs the whole way to the pin
  chassis.pid_odom_set({{12.6_in, 37.9_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_turn_set(136_deg, 100);
  chassis.pid_wait();
  // pickup: no single field element found ahead of the claw, kept as recorded
  auton::lift_when(15.8, 34.3, 2);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{{29.6_in, 20.7_in}, ez::fwd, 110},
                        {{35.2_in, 15_in}, ez::fwd, 35}}, true);
  chassis.pid_wait();
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  claw::open();
  // key point 12 (34.9, 15.5) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 13 (33.5, 15.6) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // score: blue alliance goal 3.25in at (46.64, 23.32), claw reaches 7.1 in, moved 0.0 in to line up
  auton::lift_when(35.2, 15, 25.1);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({27.9_in, 16_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{27.9_in, 16_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({19.9_in, 15.9_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{19.9_in, 15.9_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(11.6, 800, 1.5);
  claw::open();
  // pickup: pin at (46.64, 46.64), claw reaches 2.6 in, moved 0.0 in to line up
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{30.8_in, 15.9_in}, ez::rev, 100},
                        {{38.8_in, 15.9_in}, ez::rev, 35}}, true);
  lift::go_async(2.5);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // key point 16 (41.6, 14.2) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 17 (44.8, 5.1) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // score: no single field element found ahead of the claw, kept as recorded
  chassis.pid_turn_set({47.6_in, 8.2_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{47.6_in, 8.2_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({47.9_in, 0.2_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{47.9_in, 0.2_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  auton::lift_when(47.1, 10.6, 13.2);   // the lift started moving at this spot in the recording
  chassis.pid_odom_set({{47_in, 13.6_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 20 (47.2, 16.5) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 21 (45.8, 19.1) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // score: blue alliance goal 3.25in at (23.32, 46.64), claw reaches 7.1 in, moved 0.0 in to line up
  // key point 22: the robot's footprint is 0.8 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(47, 13.6, 16.4);   // the lift was already going up when it left the stop
  chassis.pid_turn_set({43.5_in, 25.9_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{43.5_in, 25.9_in}, ez::fwd, 90}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({39.6_in, 32.9_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{39.6_in, 32.9_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  lift::move_to(4.2, 800, 1.5);
  claw::open();
  // key point 23 (47.2, 16.8) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // pickup: no single field element found ahead of the claw, kept as recorded
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{45.2_in, 20.7_in}, ez::rev, 100},
                        {{48.5_in, 13.4_in}, ez::rev, 35}}, true);
  lift::go_async(2);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_turn_set(-173_deg, 100);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // score: no single field element found ahead of the claw, kept as recorded
  chassis.pid_odom_set({{{48.7_in, 9.5_in}, ez::fwd, 90},
                        {{48.7_in, 1.5_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  chassis.pid_odom_set({{48.1_in, 13.6_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 27 (46.8, 14.2) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // key point 28 (46.8, 15.4) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // score: blue alliance goal 3.25in at (23.32, 46.64), claw reaches 7.1 in, moved 0.0 in to line up
  // key point 29: the robot's footprint is 0.7 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  auton::lift_when(48.1, 13.7, 17.1);   // the lift started moving at this spot in the recording
  chassis.pid_turn_set({42.1_in, 25.2_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{{42.1_in, 25.2_in}, ez::fwd, 100},
                        {{39_in, 32.6_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(4.5, 800, 1.5);
  claw::open();
  // key point 30 (46.9, 15.9) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  // pickup: no single field element found ahead of the claw, kept as recorded
  claw::close();  // pulls in while it drives to the pickup
  chassis.pid_odom_set({{{44.6_in, 21.8_in}, ez::rev, 100},
                        {{48.2_in, 14.6_in}, ez::rev, 35}}, true);
  lift::go_async(2);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  chassis.pid_turn_set(-178_deg, 100);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::grab(450);  // waits until it has it: the robot must not leave before the claw has closed on the pin (12-21 run17)
  claw::keep_closing();
  // score: no single field element found ahead of the claw, kept as recorded
  chassis.pid_odom_set({{49_in, 11.3_in}, ez::fwd, 80}, true);
  chassis.pid_wait();   // lined up on the pin/goal: a full stop at the lead point
  chassis.pid_turn_set({49.1_in, 3.3_in}, ez::fwd, 100);   // faces the pin/goal from wherever it stopped
  chassis.pid_wait();
  chassis.pid_odom_set({{49.1_in, 3.3_in}, ez::fwd, 80}, true);   // straight in onto the pin/goal, to the odom position: a wheel-distance drive overshot 2.5 in at the first goal (12-21 run11)
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  claw::open();
  chassis.pid_odom_set({{48.3_in, 15.5_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  // key point 34 (47.3, 15.1) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set(-28_deg, 100);
  lift::go_async(19.1);   // starts the lift, the drive doesn't wait for it
  chassis.pid_wait();
  // score: blue alliance goal 3.25in at (23.32, 46.64), claw reaches 7.1 in, moved 0.0 in to line up
  // key point 36: the robot's footprint is 0.7 in inside a goal here (field CAD): it will touch the goal and stop short of this point
  chassis.pid_odom_set({{{42.5_in, 25.4_in}, ez::fwd, 100},
                        {{39.2_in, 32.7_in}, ez::fwd, 90}}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(12.9, 800, 1.5);
  claw::open();
  chassis.pid_odom_set({{44.3_in, 21.3_in}, ez::rev, 90}, true);
  chassis.pid_wait();
  chassis.pid_odom_set({{47_in, 16_in}, ez::rev, 80}, true);
  chassis.pid_wait();
  // key point 39 (46.9, 16.3) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set({46.4_in, 40.2_in}, ez::fwd, 100);
  chassis.pid_wait();
  chassis.pid_odom_set({{46.4_in, 40.2_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  chassis.pid_odom_set({{46_in, 63.2_in}, ez::fwd, 100}, true);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  lift::move_to(2.3, 800, 1.5);
  // key point 42 (46.3, 63.6) is a turn and a hop on the way: the drive turns toward the next stop and goes straight there
  chassis.pid_turn_set(-92_deg, 100);
  chassis.pid_wait();
  align::fix();   // a wall is in sensor range here: moves the odom toward what the sensors read (Kalman gain, align.cpp)
  auton::flip_toggles();   // you spun the toggle here: flips it to the auton's color
  chassis.pid_odom_set({{6_in, 62.2_in}, ez::fwd, 110}, true);
  chassis.pid_wait();
}

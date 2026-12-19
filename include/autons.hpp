#pragma once

#include "auton_helpers.hpp"

void default_constants();

// the autons
void left_auton_blue_3pin();
void right_auton_blue_3pin();   // the left one mirrored
void right_rush_toggle();
void recorded_left();   // made by tools/path_to_auton.py from a recording
void recorded_right();   // recorded_left mirrored
void first_auton();
void fourth_auton();   // generated from rec.csv (id 9810, no claw or lift on the robot): a movement test
void third_auton();    // generated from a recording (id 8356), start like the second auton
void second_auton();   // generated from a recording, flips a toggle first   // generated from a recording
void test_drive_48();   // 48 in accuracy test, tuned drive PID
void test_odom_48();    // 48 in accuracy test, odom move with tight stops

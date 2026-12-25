#pragma once

#include "auton_helpers.hpp"
#include "subsystems/align.hpp"

void default_constants();

// the autons
void left_auton_blue_3pin();
void right_auton_blue_3pin();   // the left one mirrored
void right_rush_toggle();
void recorded_left();   // made by tools/path_to_auton.py from a recording
void recorded_right();   // recorded_left mirrored
void fourth_auton();   // generated from run2.csv (recording 39158, claw and lift on)
void fifth_auton();   // generated from run3.csv (recording 26228, claw and lift on)
void sixth_auton();   // generated from run3.csv (recording 5798, claw and lift on)
void seventh_auton();   // generated from run6.csv (recording 25421, claw and lift on)
void eighth_auton();   // generated from run15.csv (recording 'redo' of the same route, 12-21)
void eleventh_auton();   // generated from run21.csv: two scores and a pickup, start (62.3, -10.3) (12-21)
void planned_auton();
void planned_skills_auton();
extern const align::Pose planned_skills_start;
extern const toggles::Color planned_skills_color;   // src/planned.cpp, written by tools/planner.html
extern const align::Pose planned_start;
extern const toggles::Color planned_color;
void skills_auton();     // 60 s skills routine from skills1.csv: 8 scores, 5 corner matchloads (12-21)
void tenth_auton();   // ninth_auton's route, faster: all three scores in under 15 s
void ninth_auton();   // generated from run16.csv: three scores and three pickups (12-21)
void test_auton();   // src/testbot.cpp: the guided measuring run
namespace testbot {
bool has_data();
void print();   // over USB
void stop();    // the run was cut short
}
void test_drive_48();   // 48 in accuracy test, tuned drive PID
void test_odom_48();    // 48 in accuracy test, odom move with tight stops

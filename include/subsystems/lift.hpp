#pragma once

#include <cstdint>

namespace lift {

void initialize();

void update(int stick);  // call every loop, stick is 127 (up), -127 (down) or 0
void go_to_height(double inches);  // only sets the target, update() does the moving
void move_to(double inches, int timeout_ms = 1500, double near_in = 0);  // for autons: goes to the height and waits until it is there. near_in > 0: returns once within that many inches (the lift stops where it is a moment later)
void go_async(double inches);      // for autons: starts going to the height and returns right away (the drive doesn't wait for the lift)
void go_to_cup_and_pin();          // button A
void go_to_pin();                  // button B
void go_to_extract_pin();          // button X
double target();                // the height it is going to (in), valid while is_homing()
bool is_homing();                  // true while going to a height

void toggle_limits();   // turns the top/bottom/floor limits off, or back on
bool limits_enabled();

bool touched();   // true for a moment after going down touched something (a goal), and stopped

double position();   // degrees above the bottom
double raw_angle();  // rotation sensor reading
std::int32_t current_ma();
double claw_distance_in();   // the lift's height (in), from the rotation sensor
bool on_rotation();          // false = the height is coming from the backup distance sensor
int sensor_mm();             // the distance sensor itself
void stop();   // cancels any height it was going to, holds where it is (the abort button)
void trace(bool on);   // prints the raw distance sensor 100 times a second while on (a debug aid for the lift sway)

}  // namespace lift

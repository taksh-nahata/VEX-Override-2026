#pragma once
#include <cstddef>

namespace align {

struct Pose { double x, y, h; };   // field frame: inches from the field center, +x right, +y up, heading 0 = up the map, clockwise positive

extern Pose expected;              // where the selected auton starts (NAN = unknown), set by main.cpp before the auton runs
constexpr Pose DEFAULT_START = {62.3, 6.0, 270.0};   // (y 6.0, not the 8.25 we typed first: the wall sensor + 4 recordings agree, see tools/path_to_auton.py true_start) where a recording starts when the selected auton has no start of its own (the wall sensors still refine it)

// WALL SNAP: while an auton runs (or while you record), every time the robot has stood still for a moment the wall sensors are read and the odom is
// pulled half way to what they say. origin = the field pose the odom's 0, 0, 0 is.
void snap_begin(Pose origin);
void snap_end();

void initialize();                 // creates the sensors that have a port in globals.hpp
bool installed();                  // at least one sensor
int raw_mm(int i);                 // one sensor's reading in mm, -1 = sees nothing / not installed (for the recorder)
bool field_start(Pose& out);        // where the robot starts on the field: the selected auton's start, or the default one (never reads the sensors). always true
bool fix();                        // at a stop near a wall: moves the odom toward what the sensors say by a Kalman gain (see align.cpp). false = no usable reading
void track(bool on);               // Kalman filter on x, y from the odom and the wall sensors, the whole auton (off again at the next start())
void start();                      // first line of a generated auton: shifts the odom by the start error, or sets it to 0, 0, 0 when it can't tell
void line(char* buf, std::size_t n);   // the live alignment text for the Brain screen
bool solve(const double* r_in, Pose prior, Pose& out, double& rms, bool landmarks = false);   // where the readings say the robot is (r_in: inches, <0 = none)

}  // namespace align

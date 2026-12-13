#pragma once
#include <cstddef>

namespace align {

struct Pose { double x, y, h; };   // field frame: inches from the field center, +x right, +y up, heading 0 = up the map, clockwise positive

extern Pose expected;              // where the selected auton starts (NAN = unknown), set by main.cpp before the auton runs

void initialize();                 // creates the sensors that have a port in globals.hpp
bool installed();                  // at least one sensor
int raw_mm(int i);                 // one sensor's reading in mm, -1 = sees nothing / not installed (for the recorder)
bool field_start(Pose& out);        // where the robot stands on the field now: the selected auton's start, replaced by what the wall sensors measure when they are fitted. false = no start known
void start();                      // first line of a generated auton: shifts the odom by the start error, or sets it to 0, 0, 0 when it can't tell
void line(char* buf, std::size_t n);   // the live alignment text for the Brain screen
bool solve(const double* r_in, Pose prior, Pose& out, double& rms);   // where the readings say the robot is (r_in: inches, <0 = none)

}  // namespace align

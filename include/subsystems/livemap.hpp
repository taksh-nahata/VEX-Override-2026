#pragma once

namespace livemap {

bool active();   // true while a recording runs (or waits to be printed): the Brain screen shows the field map instead of the text
void draw();     // call every ~100 ms while active(): draws the field once, then adds the path and moves the robot marker
// the map needs to know where the odom 0, 0, 0 is on the field: align::field_start() gives that (the selected auton's start, or the wall sensors)

}  // namespace livemap

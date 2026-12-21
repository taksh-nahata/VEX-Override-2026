// Is every sensor and motor there and giving a sane value? Run by the status task (Brain screen row 10) and printed at the start of every auton, so a dead
// or unplugged sensor is the first thing you see instead of something to hunt for from a bad run.
#include "main.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "globals.hpp"
#include "subsystems/sensorcheck.hpp"

namespace sensorcheck {
namespace {
struct Dev { const char* name; int port; pros::c::v5_device_e_t type; };

const Dev DEVS[] = {
    {"LF", PORT_DRIVE_LF, pros::c::E_DEVICE_MOTOR},       {"LB", PORT_DRIVE_LB, pros::c::E_DEVICE_MOTOR},
    {"RF", PORT_DRIVE_RF, pros::c::E_DEVICE_MOTOR},       {"RB", PORT_DRIVE_RB, pros::c::E_DEVICE_MOTOR},
    {"lift", PORT_LIFT, pros::c::E_DEVICE_MOTOR},         {"lift2", PORT_LIFT_2, pros::c::E_DEVICE_MOTOR},
    {"claw", PORT_CLAW, pros::c::E_DEVICE_MOTOR},         {"togL", PORT_TOGGLE_LEFT, pros::c::E_DEVICE_MOTOR},
    {"togR", PORT_TOGGLE_RIGHT, pros::c::E_DEVICE_MOTOR}, {"imu", PORT_IMU, pros::c::E_DEVICE_IMU},
    {"liftrot", PORT_LIFT_ROTATION, pros::c::E_DEVICE_ROTATION}, {"odomV", PORT_ODOM_VERTICAL, pros::c::E_DEVICE_ROTATION},
    {"odomH", PORT_ODOM_HORIZONTAL, pros::c::E_DEVICE_ROTATION}, {"height", PORT_CLAW_DISTANCE, pros::c::E_DEVICE_DISTANCE},
    {"eyeL", PORT_TOGGLE_COLOR_LEFT, pros::c::E_DEVICE_OPTICAL}, {"eyeR", PORT_TOGGLE_COLOR_RIGHT, pros::c::E_DEVICE_OPTICAL},
};
}  // namespace

int check(char* buf, int n) {
  int bad = 0, len = 0;
  auto add = [&](const char* what, const char* name) {
    if (len < n - 16) len += std::snprintf(buf + len, n - len, "%s%s %s", bad ? ", " : "", name, what);
    bad++;
  };
  buf[0] = 0;
  for (const Dev& d : DEVS) {
    int port = std::abs(d.port);
    pros::c::v5_device_e_t t = pros::c::get_plugged_type(port);
    if (t == pros::c::E_DEVICE_NONE) add("unplugged", d.name);
    else if (t != d.type) add("wrong device", d.name);
  }
  for (int i = 0; i < ALIGN_N; i++) {   // the wall sensors the start alignment depends on
    pros::c::v5_device_e_t t = pros::c::get_plugged_type(ALIGN_SENSORS[i].port);
    char nm[12];
    std::snprintf(nm, sizeof nm, "wall%d", ALIGN_SENSORS[i].port);
    if (t != pros::c::E_DEVICE_DISTANCE) add(t == pros::c::E_DEVICE_NONE ? "unplugged" : "wrong device", nm);
  }
  // plugged in is not the same as working: a sensor that answers with its error value
  if (pros::c::get_plugged_type(std::abs(PORT_LIFT_ROTATION)) == pros::c::E_DEVICE_ROTATION && pros::c::rotation_get_angle(std::abs(PORT_LIFT_ROTATION)) == PROS_ERR) add("no reading", "liftrot");
  if (pros::c::get_plugged_type(PORT_CLAW_DISTANCE) == pros::c::E_DEVICE_DISTANCE && pros::c::distance_get(PORT_CLAW_DISTANCE) == PROS_ERR) add("no reading", "height");
  if (pros::c::get_plugged_type(PORT_IMU) == pros::c::E_DEVICE_IMU) {
    double r = pros::c::imu_get_rotation(PORT_IMU);
    if (std::isinf(r) || std::isnan(r)) add("no reading", "imu");
  }
  if (!bad) std::snprintf(buf, n, "OK");
  return bad;
}
}  // namespace sensorcheck

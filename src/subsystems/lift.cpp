#include "api.h"
#include "globals.hpp"
#include "subsystems/lift.hpp"
#include "subsystems/recorder.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace lift {

// two motors on one shaft (MotorGroup gave a link error)
pros::Motor motor(PORT_LIFT, pros::v5::MotorGears::red, pros::v5::MotorUnits::degrees);
pros::Motor motor_2(PORT_LIFT_2, pros::v5::MotorGears::red, pros::v5::MotorUnits::degrees);
pros::Rotation rotation(PORT_LIFT_ROTATION);  // for position()
pros::Distance claw_distance(PORT_CLAW_DISTANCE);  // height comes from this

constexpr double SEEK_GAIN = 25.0;    // speed per inch of error (was 15)
constexpr int SEEK_SPEED = 110;       // max speed going to a height (was 100)
constexpr int GRAVITY_HOLD = 15;      // extra push going up
constexpr double TOLERANCE_IN = 0.4;  // close enough
constexpr int MIN_SEEK = 30;          // a preset never asks for less power than this while it is still outside the tolerance (the last 0.5 in asked for ~12: it stalled just short of the height)
constexpr double SEEK_BRAKE = 3.0;    // speed taken off per in/s the lift is already moving toward the height, so momentum doesn't carry it past
constexpr double IN_PER_DEG = 0.46;   // inches of height per degree of lift travel: the SAME number the height uses (ROT_H_PER_DEG). it was 0.22, half of it, so the brake term was half strength and the lift overshot and swayed (skills6: asked 15 from 23, dipped to 11.5 and came back) it
constexpr bool LIFT_TRACE = true;     // while an auton runs, prints the raw distance sensor every 10 ms: L,ms,distance_mm,lift_deg,seeking,power_asked,target_in. the sensor is on top of the lift, so the sway shows in it. capture with pros terminal, set false when done
volatile bool trace_on = false;
constexpr int SETTLE_MS = 150;       // a preset only counts as arrived once it has stayed within the tolerance this long. if it overshoots, it comes back

bool homing = false;
double target_in = 0;
bool height_valid = false;   // the distance sensor has a reading
bool using_rotation = false;
// the height at rotation sensor angles, in the distance sensor's inches (what every tuned height is in), measured over bare floor 2026-12-25 with TEST.
// if the lift, its string or the rotation sensor is taken apart: measure again
constexpr double LIFT_CAL[][2] = {{331.70, 1.79}, {326.87, 4.17}, {324.32, 5.12}, {322.04, 6.22}, {314.12, 9.35},
                                  {308.59, 11.85}, {301.91, 14.76}, {295.14, 17.81}, {291.80, 19.53}, {281.34, 23.82}};
constexpr double IN_PER_ROT_DEG = 0.4378;   // the average slope, used past the ends of the table


void start_ramp_task();
void start_seek_task();

void initialize() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  motor_2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  rotation.set_data_rate(5);   // its fastest: new angle and speed every 5 ms
  start_ramp_task();
  start_seek_task();
}

// position() is the height written as "degrees from the bottom" (0 at the bottom, LIFT_MAX_DEG at the top), for the limits and the screen.
// set LIFT_BOTTOM_IN to the height with the lift all the way down.
constexpr double LIFT_BOTTOM_IN = 1.30;

double position() {
  return (claw_distance_in() - LIFT_BOTTOM_IN) / IN_PER_DEG;
}

// limits in position() degrees, everything goes through move()
constexpr double LIFT_MIN_DEG = 0;
constexpr double LIFT_MAX_DEG = 97.7;  // 188.5 - 90.8
// slows down near the limits so momentum doesn't carry it past
constexpr double SLOW_ZONE_DEG = 15;   // was 30
constexpr int CREEP = 35;   // was 25
// stops the lift at the measured top and bottom of its travel, set false to move it freely
bool limits_on = true;   // the two-button macro in main.cpp flips this

// going DOWN onto a goal: it stops there when it feels it touched something, and ignores "down" for a moment so the cup doesn't get
// slammed in. it feels it two ways, either one counts: the motors' current jumps above their normal going-down level, or the lift's
// speed suddenly drops to a fraction of what it was doing while it is still being pushed down hard. both have to hold for a few loops in a row
constexpr bool CONTACT_STOP_ON = true;
constexpr int CONTACT_GRACE_MS = 250;      // ignores the start-up spike and speed-up from starting to move
constexpr int CONTACT_SPIKE_MA = 300;      // current this far above the going-down level
constexpr double CONTACT_SLOW_FRAC = 0.4;  // or speed below this fraction of its recent going-down speed
constexpr double CONTACT_MIN_SPEED = 25;   // deg/s: it has to be really moving down for the speed drop to mean anything
constexpr int CONTACT_MIN_CMD = 60;        // and be pushed down at least this hard (a preset slowing down near its height doesn't count)
constexpr int CONTACT_LOOPS = 3;           // this many 10 ms loops in a row, so one noisy reading can't stop it
constexpr int CONTACT_HOLD_MS = 600;       // how long "down" is ignored after touching
std::uint32_t down_since = 0, blocked_until = 0, touched_at = 0;
double down_base = 0, down_speed = 0;   // the current and speed while going down normally
int contact_loops = 0;

bool touched() { return touched_at != 0 && pros::millis() - touched_at < 1500; }

// returns the voltage to use: 0 while touching / just touched
int contact_filter(int voltage) {
  if (!CONTACT_STOP_ON) return voltage;
  std::uint32_t now = pros::millis();
  if (voltage >= 0) { down_since = 0; return voltage; }
  if (homing && target_in < 3.5) { down_since = 0; return voltage; }   // going to a pickup height (A, B): getting low is the point, no contact stop
  if (now < blocked_until) return 0;   // just touched: don't go further down yet
  double mA = (motor.get_current_draw() + motor_2.get_current_draw()) / 2.0;
  double dps = std::fabs(rotation.get_velocity()) / 100.0 * IN_PER_ROT_DEG / IN_PER_DEG;   // centidegrees per second -> degrees per second, scaled to the old shaft so the thresholds below still mean the same speed
  if (down_since == 0) { down_since = now; down_base = mA; down_speed = dps; contact_loops = 0; return voltage; }
  if (now - down_since < (std::uint32_t)CONTACT_GRACE_MS) { down_base = mA; down_speed = dps; return voltage; }
  bool spike = mA - down_base > CONTACT_SPIKE_MA;
  bool slowed = -voltage >= CONTACT_MIN_CMD && down_speed > CONTACT_MIN_SPEED && dps < down_speed * CONTACT_SLOW_FRAC;
  contact_loops = (spike || slowed) ? contact_loops + 1 : 0;
  if (contact_loops >= CONTACT_LOOPS) {
    blocked_until = now + CONTACT_HOLD_MS;
    touched_at = now;
    homing = false;   // a preset that was going down is cancelled, it doesn't push on
    down_since = 0;
    return 0;
  }
  if (contact_loops == 0) {   // the "normal" levels only follow the lift while nothing looks wrong
    down_base = down_base * 0.9 + mA * 0.1;
    down_speed = down_speed * 0.9 + dps * 0.1;
  }
  return voltage;
}

// the gears skip when the motors jump to full power, or go from full speed one way straight to full speed the other way. so the power is
// ramped, and turning around goes through zero and rests there for a moment first. a background task does the ramping, so it also finishes
// stopping after the last move() call (an auton stops calling update() once a height is reached)
constexpr double ACCEL_PER_MS = 1.0;    // 0 to full power in about 125 ms
constexpr double DECEL_PER_MS = 2.5;    // full power to 0 in about 50 ms (stopping is quicker so it doesn't coast past things)
constexpr double REVERSE_DECEL_PER_MS = 0.5;   // turning around (R1 then R2, or up then a preset below): slows down over ~250 ms instead of 50, so the gears don't skip
constexpr int REVERSE_PAUSE_MS = 80;    // rests at 0 at least this long before going the other way
constexpr double REVERSE_SETTLE_DPS = 15;   // ...and until the lift is nearly stopped (deg/s)
constexpr int REVERSE_MAX_MS = 300;     // but never waits longer than this (gravity can keep a coasting lift moving)
constexpr int STALE_MS = 100;           // nobody called move() for this long: treat it as "stop"
volatile int want = 0;                  // the power move() asked for, after the contact stop and the limits
volatile std::uint32_t want_at = 0;

int sgn(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }

// what the lift is asked to do: the contact stop and the slow zone near the ends are decided here, the ramp is in the task
void move(int voltage) {
  int target = contact_filter(voltage);
  if (limits_on && height_valid && target != 0) {   // no sensor reading: skip the limits
    double pos = position();
    double left = target > 0 ? LIFT_MAX_DEG - pos : pos - LIFT_MIN_DEG;   // degrees to the limit ahead
    if (left <= 0) target = 0;
    else if (left < SLOW_ZONE_DEG) {
      int cap = std::max(CREEP, static_cast<int>(127 * left / SLOW_ZONE_DEG));
      target = std::clamp(target, -cap, cap);
    }
  }
  want = target;
  want_at = pros::millis();
}

void start_ramp_task() {
  static pros::Task ramp([] {
    double cmd = 0;   // the power actually being sent
    std::uint32_t last = pros::millis(), reverse_until = 0, reverse_min = 0;
    int stopped_dir = 0;
    while (true) {
      std::uint32_t now = pros::millis();
      double dt = std::min<double>(now - last, 50);
      last = now;
      int target = pros::millis() - want_at > (std::uint32_t)STALE_MS ? 0 : want;
      int dir = sgn(cmd);
      bool turn1 = cmd != 0 && target != 0 && sgn(target) != dir;   // turning around: slow down to 0 first, gently
      std::int32_t v = rotation.get_velocity();
      bool moving = v != PROS_ERR && std::abs(v) / 100.0 > REVERSE_SETTLE_DPS;
      bool turn2 = cmd == 0 && target != 0 && sgn(target) != stopped_dir && now < reverse_until && (now < reverse_min || moving);   // and rest there until it has nearly stopped
      bool turning = turn1 || turn2;
      if (turning) target = 0;
      double rate = std::fabs(target) > std::fabs(cmd) ? ACCEL_PER_MS : turn1 ? REVERSE_DECEL_PER_MS : DECEL_PER_MS;
      double prev = cmd;
      cmd += std::clamp(target - cmd, -rate * dt, rate * dt);
      if (std::fabs(cmd) < 1) cmd = 0;
      if (cmd == 0 && prev != 0) { stopped_dir = sgn(prev); reverse_until = now + REVERSE_MAX_MS; reverse_min = now + REVERSE_PAUSE_MS; }
      bool coast = cmd == 0 && turning && (turn1 ? dir : stopped_dir) > 0;   // turning around from going UP: let it coast (hold brake at speed is what skips the gears)
      if (limits_on && cmd != 0 && height_valid) {   // never past an end, whatever the ramp says
        double pos = position();
        if ((cmd > 0 ? LIFT_MAX_DEG - pos : pos - LIFT_MIN_DEG) <= 0) cmd = 0;
      }
      if (coast) {
        motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        motor_2.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        motor.move(0);
        motor_2.move(0);
      } else if (cmd == 0) {  // stopped: lock where it is (hold brake) until something moves it
        motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        motor_2.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        motor.brake();
        motor_2.brake();
      } else {
        motor.move(static_cast<int>(cmd));
        motor_2.move(static_cast<int>(cmd));
      }
      pros::delay(10);
    }
  });
}

double raw_angle() { return rotation.get_position() / 100.0; }   // degrees, counts turns

std::int32_t current_ma() {
  return motor.get_current_draw();
}

// the lift's height above the floor. it comes from the rotation sensor, because the distance sensor looks down from the claw and sees whatever is under it:
// over a stacked goal it read the pile, so the third score thought the lift was already low and dropped the piece from up high.
// the distance sensor is the backup: used when the rotation sensor is unplugged, or says far LOWER than what is measured (nothing under the claw can do that)
static double rotation_height_in() {   // -1 = no trustworthy reading
  std::int32_t p = rotation.get_position();
  if (p == PROS_ERR) return -1;
  double deg = std::fmod(p / 100.0, 360.0);
  if (deg < 0) deg += 360;
  if (deg < 180 || deg > 345) return -1;
  constexpr int N = sizeof LIFT_CAL / sizeof LIFT_CAL[0];
  if (deg >= LIFT_CAL[0][0]) return LIFT_CAL[0][1] - (deg - LIFT_CAL[0][0]) * IN_PER_ROT_DEG;
  for (int i = 1; i < N; i++)
    if (deg >= LIFT_CAL[i][0])
      return LIFT_CAL[i][1] + (deg - LIFT_CAL[i][0]) * (LIFT_CAL[i - 1][1] - LIFT_CAL[i][1]) / (LIFT_CAL[i - 1][0] - LIFT_CAL[i][0]);
  return LIFT_CAL[N - 1][1] + (LIFT_CAL[N - 1][0] - deg) * IN_PER_ROT_DEG;
}

double claw_distance_in() {   // the height (the name is from when it was the distance sensor's)
  static double last = 0;
  int mm = claw_distance.get();
  bool seen = mm > 0 && mm < 9999;
  double rot = rotation_height_in();
  using_rotation = rot >= 0 && !(seen && mm / 25.4 > rot + 5);
  height_valid = using_rotation || seen;
  if (height_valid) last = using_rotation ? rot : mm / 25.4;
  return last;
}

bool on_rotation() { return using_rotation; }
int sensor_mm() { return claw_distance.get(); }

void toggle_limits() { limits_on = !limits_on; }
bool limits_enabled() { return limits_on; }

double target() { return target_in; }

bool is_homing() {
  return homing;
}

void go_to_height(double inches) {
  target_in = inches;
  homing = true;
}

// for autons: starts going to a height and returns right away, so the drive carries on. a background task does the moving
volatile bool async_seek = false;

void go_async(double inches) {
  go_to_height(inches);
  async_seek = true;
}

void stop() {
  async_seek = false;
  homing = false;
  move(0);
}

void trace(bool on) { trace_on = on; }

void start_seek_task() {
  static pros::Task seek([] {
    while (true) {
      if (LIFT_TRACE && trace_on)   // a repeated mm value means the sensor has not produced a new reading yet
        std::printf("L,%lu,%d,%.1f,%d,%d,%.1f,%.1f\n", static_cast<unsigned long>(pros::millis()), static_cast<int>(claw_distance.get()), position(), homing ? 1 : 0, want, target_in, claw_distance_in());   // last column: the height the lift controller uses (in)
      if (async_seek) {
        if (homing) update(0);
        else async_seek = false;   // arrived, or the driver took over
      }
      pros::delay(10);
    }
  });
}

void move_to(double inches, int timeout_ms, double near_in) {
  async_seek = false;   // this call does the moving itself
  timeout_ms = std::max<int>(timeout_ms, std::min(2500, static_cast<int>(600 + 150 * std::fabs(claw_distance_in() - inches))));   // a 10 in travel needs more than the generated 800 ms: a timeout leaves the lift stopped part way
  go_to_height(inches);
  std::uint32_t t0 = pros::millis();
  while (homing && pros::millis() - t0 < (std::uint32_t)timeout_ms &&
         !(near_in > 0 && std::fabs(claw_distance_in() - inches) < near_in)) {   // near_in: don't wait for the last bit and the settle
    update(0);
    pros::delay(10);
  }
  recorder::event("liftto", inches, claw_distance_in(), pros::millis() - t0);   // wanted, got, ms it took
}

void go_to_cup_and_pin() { go_to_height(1.65); }
void go_to_pin() { go_to_height(3.6); }
void go_to_extract_pin() { go_to_height(5.4); }

void update(int stick) {
  double height_in = claw_distance_in();   // rotation sensor height, trimmed by the distance sensor when they agree
  bool sees_something = height_valid;

  if (std::abs(stick) > 10) {  // manual control cancels the preset
    homing = false;
    bool on_floor = sees_something && height_in <= TOLERANCE_IN;
    move(stick < 0 && on_floor && limits_on ? 0 : stick);   // the floor stop is a limit too
    return;
  }

  // how fast the height is changing (in/s, + is up), smoothed, so the approach can brake early. it comes from the lift's rotation sensor (a new
  // reading every 5 ms), not from differencing the distance sensor: the distance reading only changes now and then, so between its updates the
  // difference was 0 and then a spike, and the brake term below jittered and made the four-bar shake in autons
  static double vel = 0;
  static std::uint32_t arrived_since = 0;
  std::uint32_t now = pros::millis();
  // the speed now comes from the distance sensor itself, only at the moments its reading changes (height change / time since the last change), so it does not depend on the
  // rotation sensor's degrees-per-inch (a wrong one weakened the brake and the lift went past 2 in down to 0). between changes it decays instead of reading 0
  static double last_h = height_in;
  static std::uint32_t last_t = now;
  if (std::fabs(height_in - last_h) > 0.02) {
    double v = (height_in - last_h) / std::max<std::uint32_t>(now - last_t, 10) * 1000.0;
    vel = vel * 0.6 + 0.4 * std::clamp(v, -40.0, 40.0);
    last_h = height_in; last_t = now;
  } else if (now - last_t > 120) {
    vel *= 0.8;
    last_t = now;
  }

  if (homing && !sees_something) { move(0); return; }   // one bad reading must not cancel the preset: hold, and carry on at the next good one
  if (homing) {
    double error = target_in - height_in;
    if (std::fabs(error) > TOLERANCE_IN) {
      arrived_since = 0;
      double speed_f = error * SEEK_GAIN - vel * SEEK_BRAKE;   // the second part pushes against the motion
      if (error * speed_f <= 0 || std::fabs(speed_f) < MIN_SEEK) speed_f = error > 0 ? MIN_SEEK : -MIN_SEEK;   // brake and gain cancelled out, or too weak to move it: still goes toward the height
      int speed = std::clamp(static_cast<int>(speed_f), -SEEK_SPEED, SEEK_SPEED);
      move(speed > 0 ? speed + GRAVITY_HOLD : speed);
      return;
    }
    if (arrived_since == 0) arrived_since = now;
    if (now - arrived_since < (std::uint32_t)SETTLE_MS) { move(0); return; }   // inside the tolerance: hold, and if it drifts out it goes back
  }
  arrived_since = 0;

  homing = false;
  move(0);  // hold brake keeps it up
}

}  // namespace lift

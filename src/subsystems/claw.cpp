#include "api.h"
#include "globals.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/lift.hpp"
#include "subsystems/recorder.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace claw {

// ratcheting claw. close() keeps spinning clockwise until the motor current has been at HOLD_MA or more for a steady second (or 3 s
// after it first got there), so the pin is fully pulled in. then it stops and holds. the ratchet holds the grip too. open() spins it backward long enough for the pin to drop out, then HOLDS it open so the rubber bands
// can't pull it back in until the next close().
// the numbers are a first guess, watch "claw mA" on the brain screen and tune them on the robot
constexpr int CLOSE_MV = 12000;       // millivolts, positive = clockwise = closing
constexpr int OPEN_MV = -12000;
constexpr int OPEN_HOLD_MV = -3000;   // gentle push that keeps it open (hold_open)
constexpr int HOLD_MV = 12000;        // after a grip the claw keeps this on until the next claw action. lower it if the motor gets hot
constexpr int OPEN_MS_BASE = 1000;    // how long it spins backward with the lift at the bottom, long enough to fully let go
constexpr int OPEN_MS_PER_IN = 50;    // plus this much per inch of lift height: a pin or cup dropped from higher up takes longer to fall out
constexpr int OPEN_MS_MAX = 2200;
constexpr int GRACE_MS = 150;         // ignores the current spike from just starting up
constexpr int GRIP_MA = 650;          // measured: 520-570 mA spinning empty, 1040-1580 mA gripping. also used to judge a timed-out grab
constexpr int GOT_MA = 850;           // grabbed(): smoothed current this high means something is in it (logs: empty peaks 750-785 mA, the weakest grip 857)
constexpr int GOT_LOOPS = 8;          // ... for this many 10 ms loops
constexpr int HOLD_MA = 1400;         // once the (smoothed) current is at least this, it is pulling on something
constexpr int STEADY_LOOPS = 100;     // it stops and holds once the current has stayed at HOLD_MA or more for this many 10 ms loops (1 s). a dip only
                                      // takes one away, it doesn't reset
constexpr int MAX_AFTER_MS = 3000;    // or this long after it first reached HOLD_MA, even if the current wasn't steady

enum State { IDLE, CLOSING, OPENING, HOLDING, HOLD_OPEN };

pros::Motor motor(PORT_CLAW, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
volatile State state = IDLE;
volatile int hold_mv = 12000;   // the power HOLDING uses
volatile bool want_close = false;   // close() was called during an open
volatile int open_ms = OPEN_MS_BASE;   // how long this open() spins backward, set from the lift height
volatile std::uint32_t started = 0;
bool is_closed = false;
volatile double vel = 0;        // for the brain screen
volatile int peak = 0;         // highest current since the last close() started, for tuning GRIP_MA
volatile bool grip_stop = false;  // the last close() has gripped something
volatile bool got_now = false;    // grabbed()

// background task so the spin doesn't stall driving, and the motor only runs while it has a job
void initialize() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // the ratchet holds the grip, the motor doesn't have to
  static pros::Task runner([] {
    State last = IDLE;
    int n = 0, steady = 0, loaded = 0;
    double top_vel = 0;             // free speed of this close, to see it slow down
    std::uint32_t first_high = 0;   // when the current first reached HOLD_MA
    double ma_avg = 0;
    while (true) {
      State s = state;
      std::uint32_t t = pros::millis() - started;
      if (s != last) { n = 0; steady = 0; first_high = 0; ma_avg = 0; loaded = 0; top_vel = 0; if (s != HOLDING) got_now = false; }
      last = s;
      if (s == CLOSING) {
        motor.move_voltage(CLOSE_MV);
        int mA = motor.get_current_draw();
        if (t > GRACE_MS && mA > peak) peak = mA;
        ma_avg = n == 0 ? mA : ma_avg * 0.7 + mA * 0.3;   // smoothed, one low reading doesn't count
        vel = std::fabs(motor.get_actual_velocity());
        n++;
        if (t > GRACE_MS) top_vel = std::max(top_vel, static_cast<double>(vel));
        bool load = t > GRACE_MS && (ma_avg >= GOT_MA || (top_vel > 60 && vel < 0.6 * top_vel && ma_avg > GRIP_MA));
        loaded = load ? loaded + 1 : 0;
        got_now = loaded >= GOT_LOOPS;
        bool high = t > GRACE_MS && ma_avg >= HOLD_MA;
        if (high && first_high == 0) first_high = pros::millis();
        steady = high ? steady + 1 : (steady > 0 ? steady - 1 : 0);
        if (steady >= STEADY_LOOPS || (first_high && pros::millis() - first_high > MAX_AFTER_MS)) {   // no other time limit: L1 again opens it if nothing ever grips
          grip_stop = true;
          keep_closing();   // it has a pin: keeps pulling in until the next claw action
        }
      } else if (s == OPENING) {
        motor.move_voltage(OPEN_MV);
        if (t > (std::uint32_t)open_ms) {
          if (want_close) {   // close() was called while it was still opening: it starts now, after the pin has had time to drop
            want_close = false;
            peak = 0;
            grip_stop = false;
            motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
            started = pros::millis();
            state = CLOSING;
          } else {
            state = IDLE;
          }
        }
      } else if (s == HOLDING) {
        motor.move_voltage(hold_mv);   // keeps pulling in until the next claw action
      } else if (s == HOLD_OPEN) {
        motor.move_voltage(OPEN_HOLD_MV);   // stays open until the next claw action
      } else {
        motor.move_voltage(0);
      }
      pros::delay(10);
    }
  });
}

void close() {
  if (state == OPENING) {   // never cuts an open short (the pin hasn't dropped yet): it closes as soon as the open is done
    want_close = true;
    is_closed = true;
    return;
  }
  peak = 0;
  grip_stop = false;
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // spinning with no pin yet: coast. it switches to hold once it grips
  started = pros::millis();
  state = CLOSING;
  is_closed = true;
}

void close_now() {
  if (state != OPENING) return;
  want_close = false;
  peak = 0;
  grip_stop = false;
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  started = pros::millis();
  state = CLOSING;
  is_closed = true;
}

void open() {
  recorder::event("open", lift::claw_distance_in(), is_closed ? 1 : 0);   // lift height it opens at, and whether it was closed (holding something)
  want_close = false;
  open_ms = std::min(OPEN_MS_MAX, OPEN_MS_BASE + static_cast<int>(OPEN_MS_PER_IN * std::clamp(lift::claw_distance_in(), 0.0, 30.0)));   // higher lift = stays open longer
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // opening: coast
  started = pros::millis();
  state = OPENING;
  is_closed = false;
}

void hold_open() {
  want_close = false;
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  state = HOLD_OPEN;
  is_closed = false;
}

void stop() {
  want_close = false;
  state = IDLE;
  motor.move_voltage(0);
}

void close_when_pin() { close(); }  // no pin sensor, the current spike tells it when it has the pin

// one line in an auton: after a grab, keeps the claw motor running closed until the next claw::open / close / release / grab
void keep_closing() {
  want_close = false;
  hold_mv = HOLD_MV;
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);   // it has a pin: hold
  state = HOLDING;
  is_closed = true;
}

bool closed() { return is_closed && (state == IDLE || state == HOLDING); }  // true once it has finished gripping

bool grab(int timeout_ms) {
  if (state != CLOSING) close();   // already closing (claw_close_when started it on the way in): keep that going, don't restart it
  std::uint32_t t0 = state == CLOSING ? started : pros::millis();   // timeout counts from when the claw started closing
  while ((state == CLOSING || state == OPENING) && pros::millis() - t0 < (std::uint32_t)timeout_ms) pros::delay(10);   // OPENING: close() is waiting for the open to finish
  if (state == CLOSING) {   // timer ran out: stop spinning. if it was pulling hard it very likely has the thing, so count that as a grip
    grip_stop = peak > GRIP_MA + 150;
    if (grip_stop) keep_closing();
    else { motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST); state = IDLE; }
  }
  recorder::event("grab", grip_stop, peak, pros::millis() - t0);   // gripped?, peak mA, ms it took
  return grip_stop;
}

void release() {
  open();
  while (state == OPENING) pros::delay(10);
}


void toggle() {
  is_closed ? open() : close();
}

std::int32_t peak_ma() { return peak; }
int velocity_rpm() { return (int)vel; }
bool gripped() { return grip_stop; }
bool grabbed() { return state == CLOSING ? got_now : state == HOLDING && grip_stop; }
std::int32_t current_ma() { return motor.get_current_draw(); }
const char* state_name() { return state == CLOSING ? "closing" : state == OPENING ? "opening" : state == HOLDING ? "holding" : is_closed ? "closed" : "open"; }

}  // namespace claw

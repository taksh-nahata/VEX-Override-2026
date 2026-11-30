#include "api.h"
#include "globals.hpp"
#include "subsystems/claw.hpp"
#include <cmath>
#include <cstdint>

namespace claw {

// ratcheting claw. close() keeps spinning clockwise until the motor STALLS (current is high and it has stopped turning, so the
// ratchet has the pin), then it stops. A pin being pulled in only slows it down, so it keeps pulling until it really stops.
// and the ratchet holds. open() spins it backward long enough for the pin to drop out, then HOLDS it open so the rubber bands
// can't pull it back in until the next close().
// the numbers are a first guess, watch "claw mA" on the brain screen and tune them on the robot
constexpr int CLOSE_MV = 12000;       // millivolts, positive = clockwise = closing
constexpr int OPEN_MV = -12000;
constexpr int HOLD_MV = 12000;        // keep_closing(): keeps this on the claw so the grip can't slip. lower it if the motor gets hot
constexpr int OPEN_MS = 1300;         // how long it spins backward, long enough to fully let go (was 800)
constexpr int GRACE_MS = 150;         // ignores the current spike from just starting up
constexpr int MIN_CLOSE_MS = 400;     // never decides it has gripped before this, it needs time to pull the pin in
constexpr int GRIP_MA = 650;          // stalled means the (smoothed) current is at least this. measured: 520-570 mA spinning empty, 1040-1580 mA gripping
constexpr double STALL_DEG = 40;      // and the claw moved less than this in the last 200 ms. spinning empty it moves about 650. a ratchet clicking
                                      // through the grip or a rubber band pulling back made the old instant-rpm check miss it, this averages over 200 ms
constexpr int GRIP_LOOPS = 10;        // needs this many "stalled" loops. a loop that isn't stalled only takes one away (it used to reset to 0)
constexpr int WINDOW = 20;            // loops (10 ms each) the movement is measured over

enum State { IDLE, CLOSING, OPENING, HOLDING };

pros::Motor motor(PORT_CLAW, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
volatile State state = IDLE;
volatile std::uint32_t started = 0;
bool is_closed = false;
volatile double vel = 0;        // for the brain screen
volatile int peak = 0;         // highest current since the last close() started, for tuning GRIP_MA
volatile bool grip_stop = false;  // the last close() has gripped something

// background task so the spin doesn't stall driving, and the motor only runs while it has a job
void initialize() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // the ratchet holds the grip, the motor doesn't have to
  static pros::Task runner([] {
    int pushing = 0;
    State last = IDLE;
    double hist[WINDOW] = {0};   // motor position over the last 200 ms
    int idx = 0, n = 0;
    double ma_avg = 0;
    while (true) {
      State s = state;
      std::uint32_t t = pros::millis() - started;
      if (s != last) { pushing = 0; n = 0; ma_avg = 0; }
      last = s;
      if (s == CLOSING) {
        motor.move_voltage(CLOSE_MV);
        int mA = motor.get_current_draw();
        if (t > GRACE_MS && mA > peak) peak = mA;
        ma_avg = n == 0 ? mA : ma_avg * 0.7 + mA * 0.3;   // smoothed, one low reading doesn't count
        vel = std::fabs(motor.get_actual_velocity());
        double pos = motor.get_position();
        hist[idx] = pos;
        idx = (idx + 1) % WINDOW;
        n++;
        double moved = n >= WINDOW ? std::fabs(pos - hist[idx]) : 1e9;   // hist[idx] is now the oldest position
        bool stalled = t > MIN_CLOSE_MS && ma_avg > GRIP_MA && moved < STALL_DEG;
        pushing = stalled ? pushing + 1 : (pushing > 0 ? pushing - 1 : 0);
        if (pushing >= GRIP_LOOPS) { grip_stop = true; state = IDLE; }   // no time limit: L1 again opens it if nothing ever grips
      } else if (s == OPENING) {
        motor.move_voltage(OPEN_MV);
        if (t > OPEN_MS) state = IDLE;
      } else if (s == HOLDING) {
        motor.move_voltage(HOLD_MV);   // keeps pulling in until the next claw action
      } else {
        motor.move_voltage(0);
      }
      pros::delay(10);
    }
  });
}

void close() {
  peak = 0;
  grip_stop = false;
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);  // closed: the ratchet holds the grip
  started = pros::millis();
  state = CLOSING;
  is_closed = true;
}

void open() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);  // open: stay out, don't spring back
  started = pros::millis();
  state = OPENING;
  is_closed = false;
}

void close_when_pin() { close(); }  // no pin sensor, the current spike tells it when it has the pin

// one line in an auton: after a grab, keeps the claw motor running closed until the next claw::open / close / release / grab
void keep_closing() {
  motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
  state = HOLDING;
  is_closed = true;
}

bool closed() { return is_closed && (state == IDLE || state == HOLDING); }  // true once it has finished gripping

bool grab(int timeout_ms) {
  close();
  std::uint32_t t0 = pros::millis();
  while (state == CLOSING && pros::millis() - t0 < (std::uint32_t)timeout_ms) pros::delay(10);
  if (state == CLOSING) {   // timer ran out: stop spinning. if it was pulling hard it very likely has the thing, so count that as a grip
    state = IDLE;
    grip_stop = peak > GRIP_MA + 150;
  }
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
std::int32_t current_ma() { return motor.get_current_draw(); }
const char* state_name() { return state == CLOSING ? "closing" : state == OPENING ? "opening" : state == HOLDING ? "holding" : is_closed ? "closed" : "open"; }

}  // namespace claw

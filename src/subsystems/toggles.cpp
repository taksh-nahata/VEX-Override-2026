#include "api.h"
#include <algorithm>
#include "globals.hpp"
#include "subsystems/toggles.hpp"

namespace toggles {

// first guesses, point each sensor at a red, blue and yellow toggle and read the hue and prox on the brain screen to tune these
constexpr int RUN_MV = 6000;      // millivolts, forward (half speed: the color sensor gets more readings per turn, and it stops sooner)
constexpr int TIMEOUT_MS = 3000;  // gives up so a missed color doesn't spin it forever
constexpr int PROX_MIN = 100;     // optical proximity 0-255: the toggle has to be this close to count
constexpr int SEEN_LOOPS = 3;     // readings in a row, so one noisy reading doesn't stop it
constexpr int SETTLE_MS = 40;     // the sensor light needs a moment to come on before the readings mean anything
constexpr int INTEGRATION_MS = 10;  // how long the sensor looks per reading. the default is 100 ms, which is far too slow for a spinning toggle

Color target = RED;

// hue is 0-360. red wraps around 0
bool is_target(double hue) {
  // measured: red 4-13, blue 213-221, yellow 51-55. narrow, so the blend between two colors while it spins doesn't count
  return target == RED ? (hue < 20 || hue > 345) : (hue > 200 && hue < 240);
}

// 5.5 W motors are fixed at 200 rpm, which PROS calls green
pros::Motor left_motor(PORT_TOGGLE_LEFT, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
pros::Motor right_motor(PORT_TOGGLE_RIGHT, pros::v5::MotorGears::green, pros::v5::MotorUnits::degrees);
pros::Optical left_eye(PORT_TOGGLE_COLOR_LEFT);
pros::Optical right_eye(PORT_TOGGLE_COLOR_RIGHT);

volatile bool active = false;
volatile std::uint32_t started = 0;
volatile int limit_ms = TIMEOUT_MS;   // how long this run may take
volatile double last_hue[2] = {0, 0};   // from the last time the sensors were on, for the brain screen
volatile int last_prox[2] = {0, 0};

// seeing the color only means the face of the toggle has started to come around. so after the first sighting it keeps turning
// extra_deg more (motor degrees) to push the toggle all the way over. tune it with TOGGLE TEST
volatile double extra_deg = 0;
volatile bool until_one = false;   // auton: stops both motors as soon as ONE sensor has seen the color and finished. L2 waits for both
volatile bool jogging = false;   // TOGGLE TEST is turning the motors by hand
volatile bool manual_right = false;   // UP is held: the right toggle motor is turning by hand

struct Side {
  int seen = 0;
  bool done = false, finishing = false;
  double detect_at = 0;   // motor position when the color was first seen
};

// one side: runs until its own sensor has seen the target color a few readings in a row, then turns extra_deg more and stops
void step(pros::Optical& eye, pros::Motor& motor, int side, Side& s) {
  if (!s.done && !s.finishing && pros::millis() - started > SETTLE_MS) {
    double hue = eye.get_hue();
    int prox = eye.get_proximity();
    last_hue[side] = hue;
    last_prox[side] = prox;
    s.seen = (prox > PROX_MIN && is_target(hue)) ? s.seen + 1 : 0;
    if (s.seen >= SEEN_LOOPS) { s.finishing = true; s.detect_at = motor.get_position(); }
  }
  if (s.finishing && motor.get_position() - s.detect_at >= extra_deg) s.done = true;
  motor.move_voltage(s.done ? 0 : RUN_MV);
}

void initialize() {
  left_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);   // stops right away when it sees the color, coasting was the extra turn at the end
  right_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
  left_eye.set_integration_time(INTEGRATION_MS);
  right_eye.set_integration_time(INTEGRATION_MS);
  left_eye.set_led_pwm(0);   // the sensors only turn on while the toggle button is running them
  right_eye.set_led_pwm(0);
  static pros::Task runner([] {
    Side left, right;
    bool was_active = false;
    while (true) {
      if (active) {
        if (!was_active) { left = Side(); right = Side(); left_eye.set_led_pwm(100); right_eye.set_led_pwm(100); }
        step(left_eye, left_motor, 0, left);
        step(right_eye, right_motor, 1, right);
        bool finished = until_one ? (left.done || right.done) : (left.done && right.done);  // auton: one side is enough
        if (finished || pros::millis() - started > (std::uint32_t)limit_ms) active = false;
      } else {
        if (was_active) { left_eye.set_led_pwm(0); right_eye.set_led_pwm(0); }
        if (!jogging) left_motor.brake();
        if (!jogging && !manual_right) right_motor.brake();
      }
      was_active = active;
      pros::delay(5);
    }
  });
}

void run() {
  if (active) { active = false; return; }
  limit_ms = TIMEOUT_MS;
  until_one = false;
  started = pros::millis();
  active = true;
}

void go_to(Color color, int timeout_ms) {
  target = color;
  active = false;   // stop a run that is already going and let it reset
  pros::delay(30);
  limit_ms = timeout_ms;
  until_one = true;
  started = pros::millis();
  active = true;
  while (active) pros::delay(10);
}

void next_color() { target = target == RED ? BLUE : RED; }
void set_color(Color color) { target = color; }

// hold UP: the right toggle motor turns forward (the same way the automatic flip goes), let go and it stops
void spin_right(bool on) {
  if (active) return;
  manual_right = on;
  if (on) right_motor.move_voltage(RUN_MV);
}

// for TOGGLE TEST: turn both motors by hand, and read how far they have turned
void jog(int mv) {
  if (active) return;
  jogging = mv != 0;
  left_motor.move_voltage(mv);
  right_motor.move_voltage(mv);
}
void positions(double& left, double& right) {
  left = left_motor.get_position();
  right = right_motor.get_position();
}
void set_extra_deg(double deg) { extra_deg = std::max(0.0, deg); }
double get_extra_deg() { return extra_deg; }
const char* target_name() { return target == RED ? "RED" : "BLUE"; }
bool running() { return active; }
bool spinning() { return active || manual_right || jogging; }

void sample(double hue[2], int prox[2]) {
  left_eye.set_led_pwm(100);
  right_eye.set_led_pwm(100);
  pros::delay(150);
  double h[2] = {0, 0};
  int p[2] = {0, 0};
  for (int i = 0; i < 10; i++) {
    h[0] += left_eye.get_hue();   p[0] += left_eye.get_proximity();
    h[1] += right_eye.get_hue();  p[1] += right_eye.get_proximity();
    pros::delay(20);
  }
  for (int s = 0; s < 2; s++) { hue[s] = h[s] / 10; prox[s] = p[s] / 10; }
  left_eye.set_led_pwm(0);
  right_eye.set_led_pwm(0);
}

double hue_left() { return last_hue[0]; }
int prox_left() { return last_prox[0]; }
double hue_right() { return last_hue[1]; }
int prox_right() { return last_prox[1]; }

}  // namespace toggles

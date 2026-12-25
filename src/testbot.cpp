#include <cstdarg>
#include <cstdio>
#include <string>

#include "main.h"

// TEST: a short drive that checks the straight drives stop where told and how far the odom drifts. pick TEST on the controller, press DOWN, press A.
// everything goes to /usd/test.txt, and tapping the Brain screen afterwards prints it over USB (no SD card needed).
namespace testbot {

static std::string data;
static std::size_t saved = 0;
static volatile int step = 0;   // the step being sampled, 0 = not sampling
static pros::Mutex lock;

static void add(const char* fmt, ...) {
  char line[160];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(line, sizeof line, fmt, args);
  va_end(args);
  bool locked = lock.take(50);
  data += line;
  data += '\n';
  if (locked) lock.give();
}

// 10 times a second while a step is on: D,step,ms,odom x,y,heading,claw distance in,sensor mm back,right,left,gripped
static void sampler() {
  while (true) {
    if (step)
      add("D,%d,%lu,%.2f,%.2f,%.1f,%.2f,%d,%d,%d,%d", step, static_cast<unsigned long>(pros::millis()), chassis.odom_x_get(), chassis.odom_y_get(),
          chassis.odom_theta_get(), lift::claw_distance_in(), align::raw_mm(0), align::raw_mm(1), align::raw_mm(2), claw::gripped());
    pros::delay(100);
  }
}

static void save() {
  if (!pros::usd::is_installed()) return;
  FILE* f = std::fopen("/usd/test.txt", saved ? "a" : "w");
  if (!f) return;
  std::fwrite(data.data() + saved, 1, data.size() - saved, f);
  std::fclose(f);
  saved = data.size();
}

static void say(const char* a, const char* b = "", const char* c = "") {
  const char* rows[] = {a, b, c};
  for (int i = 0; i < 3; i++) {
    master.print(i, 0, "%-15s", rows[i]);
    pros::delay(60);   // the controller drops commands that come faster
  }
}

static void press_a(const char* a, const char* b, const char* c = "then press A") {
  say(a, b, c);
  master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);   // forget an old press
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  say("wait...", "hands off");
  pros::delay(1000);
}

static void begin(int n, const char* name) {
  add("M,%d,%lu,%s", n, static_cast<unsigned long>(pros::millis()), name);
  step = n;
}

static void end() {
  step = 0;
  pros::delay(120);
  save();
  master.rumble(".");
}

static void moved(int n, const char* name) {   // the motion just commanded: sample it and the standstill after it
  begin(n, name);
  chassis.pid_wait();
  pros::delay(1200);
  end();
}

static void zero() {
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  if (!chassis.odom_enabled()) chassis.odom_enable(true);
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);
}

static void hands_on(bool on) {   // on: the drive lets go so the robot can be pushed
  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(0, 0);
  chassis.drive_brake_set(on ? pros::E_MOTOR_BRAKE_COAST : pros::E_MOTOR_BRAKE_HOLD);
}

// drive check only: still at the start, out and back on straights and a curve, still at the start again. the wall readings before and after are the
// truth the odom is compared with. press A once, it does the rest
static void run() {
  static pros::Task task(sampler);
  data.clear();
  data.reserve(100000);
  saved = 0;
  add("H,drive2,%lu", static_cast<unsigned long>(pros::millis()));
  press_a("LEFT start.", "IT WILL DRIVE", "4ft clear, A");
  say("driving", "Y = STOP");
  zero();
  begin(1, "start");
  pros::delay(1500);
  end();
  lift::move_to(2.0, 3000, 0.4);   // off the floor before driving

  // everything happens 10 in out from the wall behind the start: the back is only ~1 in from it
  chassis.pid_drive_set(10_in, 60, true);
  moved(9, "off_wall");
  if (std::fabs(chassis.odom_y_get() - 10) > 4) {   // the straight drive did not stop where told: end here, before it runs into something
    hands_on(false);
    add("E,drive_wrong,%.2f", chassis.odom_y_get());
    save();
    say("DRIVE WRONG", "stopped", "send file");
    return;
  }
  chassis.pid_drive_set(24_in, 70, true);
  moved(10, "forward24");
  chassis.pid_drive_set(-24_in, 70, true);
  moved(13, "back24");
  chassis.pid_drive_set(24_in, 110, true);
  moved(14, "fast_forward24");
  chassis.pid_drive_set(-24_in, 110, true);
  moved(15, "fast_back24");
  chassis.pid_odom_set({{-12_in, 34_in, -45_deg}, ez::fwd, 90}, true);
  moved(16, "curve_to -12,34,-45");
  chassis.pid_odom_set({{0_in, 10_in}, ez::rev, 80}, true);
  moved(17, "curve_back");
  chassis.pid_turn_set(0_deg, 70);
  moved(18, "square_up");
  chassis.pid_drive_set(-10_in, 40, true);
  moved(19, "back_to_start");
  begin(2, "end");
  pros::delay(1500);
  end();

  add("E,done");
  save();
  say("DONE. send file", pros::usd::is_installed() ? "SD: test.txt" : "no SD card:", pros::usd::is_installed() ? "" : "laptop+tap scr");
}

bool has_data() { return !data.empty(); }

void stop() {   // Y stopped the run half way: keep what there is
  if (!step) return;
  step = 0;
  pros::delay(120);
  save();
}

void print() {   // twice, numbered, so a line the USB link drops in one pass is in the other
  for (int pass = 0; pass < 2; pass++) {
    std::printf("\nTEST_BEGIN\n");
    pros::delay(300);
    int n = 0;
    for (std::size_t a = 0, b; (b = data.find('\n', a)) != std::string::npos; a = b + 1) {
      std::printf("T,%d,%.*s\n", n++, static_cast<int>(b - a), data.data() + a);
      pros::delay(10);
    }
    std::printf("TEST_END,%d\n", n);
    pros::delay(500);
  }
}

}  // namespace testbot

void test_auton() { testbot::run(); }

#include <cstdarg>
#include <cstdio>
#include <string>

#include "main.h"

// TEST: a guided run that measures what the wall sensors, the odom and tools/planner.html need. pick TEST on the controller, press DOWN, do what the
// controller screen says. everything goes to /usd/test.txt, and tapping the Brain screen afterwards prints it over USB (no SD card needed).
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

static void run() {
  static pros::Task task(sampler);
  data.clear();
  data.reserve(300000);
  saved = 0;
  add("H,test1,%lu", static_cast<unsigned long>(pros::millis()));
  for (int k = 0; k < ALIGN_N; k++)
    add("S,%d,%.2f,%.2f,%.0f,%.2f", ALIGN_SENSORS[k].port, ALIGN_SENSORS[k].x, ALIGN_SENSORS[k].y, ALIGN_SENSORS[k].deg, ALIGN_SENSORS[k].z);
  add("O,%.3f,%.3f", ODOM_VERTICAL_OFFSET, ODOM_HORIZONTAL_OFFSET);
  hands_on(true);

  // 1: what the sensors read at the two start spots, put down three times each
  const char* spots[] = {"LEFT start", "RIGHT start"};
  for (int side = 0; side < 2; side++)
    for (int k = 1; k <= 3; k++) {
      char title[16];
      std::snprintf(title, sizeof title, "%d/6 pick up,", side * 3 + k);
      press_a(title, spots[side], "set down, A");
      zero();
      begin(side * 3 + k, spots[side]);
      pros::delay(1500);
      end();
    }

  // 2: drives by itself from the left start
  press_a("LEFT start.", "IT WILL DRIVE", "4ft clear, A");
  say("driving", "Y = STOP");
  hands_on(false);
  zero();
  lift::move_to(2.0, 3000, 0.4);   // off the floor before driving
  // everything happens 10 in out from the wall behind the start: the back is only ~1 in from it, so turning or curving in there would hit it
  chassis.pid_drive_set(10_in, 60, true);
  moved(9, "off_wall");
  chassis.pid_drive_set(24_in, 70, true);
  moved(10, "forward24");
  for (int h : {90, 180, 270, 360}) {
    chassis.pid_turn_set(h * 1_deg, 70);
    moved(11, "turn_cw");
  }
  for (int h : {270, 180, 90, 0}) {
    chassis.pid_turn_set(h * 1_deg, 70);
    moved(12, "turn_ccw");
  }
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

  // 3: the lift by itself
  say("lift moving", "stand clear");
  for (double h : {2.0, 4.2, 5.4, 9.5, 14.2, 15.0, 23.9, 9.5, 2.0}) {
    begin(20, "lift");
    std::uint32_t t0 = pros::millis();
    lift::move_to(h, 3000, 0.4);
    add("L,%.1f,%.2f,%lu", h, lift::claw_distance_in(), static_cast<unsigned long>(pros::millis() - t0));
    pros::delay(400);
    end();
  }
  chassis.pid_drive_set(-10_in, 40, true);   // back to the start spot, lift down
  moved(19, "back_to_start");
  hands_on(true);

  // 4: the claw, empty and then on a pin (it keeps the pin)
  press_a("claw test:", "keep it EMPTY");
  claw::open();
  pros::delay(700);
  for (int full = 0; full < 2; full++) {
    if (full) {
      claw::open();
      press_a("stand a PIN in", "the open claw");   // on the floor, so it stays there when you let go
    }
    std::uint32_t t0 = pros::millis();
    bool got = claw::grab(1500);
    add("C,%d,%d,%ld,%lu", full, got, static_cast<long>(claw::peak_ma()), static_cast<unsigned long>(pros::millis() - t0));
    if (full && got) claw::keep_closing();
  }

  // 5: pushed by hand from the start to the goal, then to a pickup: where the robot really has to be
  lift::move_to(4.2, 3000, 0.4);
  press_a("LEFT start,", "holding pin");
  zero();
  begin(30, "push_to_goal");
  press_a("PUSH: pin over", "auton's goal", "then press A");
  end();
  begin(31, "at_goal");
  pros::delay(1000);
  end();
  claw::open();
  pros::delay(700);
  lift::move_to(9.5, 3000, 0.4);   // up off the goal first: lowering here would drive the claw into it
  press_a("pull robot", "off the goal");
  lift::move_to(2.0, 3000, 0.4);
  begin(32, "push_to_pickup");
  press_a("PUSH: claw on", "auton's 1st", "pickup, A");
  end();
  begin(33, "at_pickup");
  pros::delay(1000);
  end();

  add("E,done");
  save();
  hands_on(false);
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

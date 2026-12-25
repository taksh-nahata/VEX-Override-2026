#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>

#include "main.h"

// TEST: where are the odom pods, and do they agree going out and coming back? pick TEST on the controller, press DOWN, press A.
// it drives straight out and back, spins 5 turns each way, and comes home. it reads the pods RAW (odom settings don't matter) and the wall sensors
// after every move. offset = how far a pod rolled / radians turned. everything goes to /usd/test.txt, tapping the Brain screen prints it over USB.
extern ez::tracking_wheel vertical_tracker, horizontal_tracker;

namespace testbot {

static std::string data;

static void add(const char* fmt, ...) {
  char line[160];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(line, sizeof line, fmt, args);
  va_end(args);
  data += line;
  data += '\n';
}

static void save() {
  if (data.empty() || !pros::usd::is_installed()) return;
  FILE* f = std::fopen("/usd/test.txt", "w");
  if (!f) return;
  std::fwrite(data.data(), 1, data.size(), f);
  std::fclose(f);
}

static void say(const char* a, const char* b = "", const char* c = "") {
  const char* rows[] = {a, b, c};
  for (int i = 0; i < 3; i++) {
    master.print(i, 0, "%-15s", rows[i]);
    pros::delay(60);   // the controller drops commands that come faster
  }
}

struct Read { double v, h, th; };

// standing still: P,name,vertical pod in,sideways pod in,imu deg,sensor mm back,right,left
static Read point(const char* name) {
  pros::delay(1200);
  Read r = {vertical_tracker.get(), horizontal_tracker.get(), chassis.drive_imu_get()};
  add("P,%s,%.3f,%.3f,%.2f,%d,%d,%d", name, r.v, r.h, r.th, align::raw_mm(0), align::raw_mm(1), align::raw_mm(2));
  save();
  return r;
}

static void straight(double inches, int speed) {
  chassis.pid_drive_set(inches * 1_in, speed, true);
  chassis.pid_wait();
}

static void spin(int dir) {   // 5 turns in place, dir +1 = clockwise
  double t0 = chassis.drive_imu_get();
  std::uint32_t start = pros::millis();
  chassis.drive_mode_set(ez::DISABLE);
  chassis.drive_set(40 * dir, -40 * dir);
  while (std::fabs(chassis.drive_imu_get() - t0) < 5 * 360 && pros::millis() - start < 30000) pros::delay(10);
  chassis.drive_set(0, 0);
}

static void run() {
  data.clear();
  add("H,pods1,%.3f,%.3f", ODOM_VERTICAL_OFFSET, ODOM_HORIZONTAL_OFFSET);
  say("LEFT start.", "IT DRIVES+SPINS", "clear it, A");
  master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);   // forget an old press
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  say("driving", "Y = STOP");
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.odom_xyt_set(0_in, 0_in, 0_deg);   // heading 0 = where it sits now, or the first drive swings round to hold the old heading
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  point("start");
  lift::move_to(2.0, 3000, 0.4);   // off the floor before driving

  straight(10, 60);   // the back is only ~1 in from the wall at the start
  point("out10");
  straight(24, 70);
  point("fwd1");
  straight(-24, 70);
  point("back1");
  straight(24, 70);
  Read a = point("fwd2");
  spin(1);
  Read b = point("cw");
  spin(-1);
  Read c = point("ccw");
  chassis.pid_turn_set(chassis.drive_imu_get() - std::remainder(chassis.drive_imu_get(), 360.0), 60);   // square to the wall again
  chassis.pid_wait();
  point("square");
  straight(-24, 70);
  point("back2");
  straight(-10, 40);
  point("end");

  // inches from the center the robot really turns about, both directions averaged (+v = left of it, +h = in front of it)
  double rad1 = (b.th - a.th) * M_PI / 180, rad2 = (c.th - b.th) * M_PI / 180;
  double v = ((b.v - a.v) / rad1 + (c.v - b.v) / rad2) / 2, h = ((b.h - a.h) / rad1 + (c.h - b.h) / rad2) / 2;
  add("E,done,%.3f,%.3f", v, h);
  save();
  char res[16];
  std::snprintf(res, sizeof res, "V %.2f H %.2f", v, h);
  say("DONE. send file", res, pros::usd::is_installed() ? "SD: test.txt" : "laptop+tap scr");
}

bool has_data() { return !data.empty(); }

void stop() { save(); }   // Y stopped the run half way: keep what there is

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

#include <cstdarg>
#include <cstdio>
#include <string>

#include "main.h"

// TEST: measures the lift: what the rotation sensor reads at each height. pick TEST on the controller, press DOWN, press A.
// everything goes to /usd/test.txt, tapping the Brain screen prints it over USB.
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

// P,asked height in,rotation sensor deg,distance sensor mm (average of 10): the lift standing still over open floor, going up and coming down
static void run() {
  data.clear();
  add("H,lift1");
  say("NOTHING under", "the lift. it", "goes UP, A");
  master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A);   // forget an old press
  while (!master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) pros::delay(20);
  say("measuring", "Y = STOP");
  for (double h : {2.0, 4.0, 6.0, 9.5, 12.0, 15.0, 18.0, 21.0, 24.0, 18.0, 15.0, 9.5, 5.0, 2.0}) {
    lift::move_to(h, 3000);
    pros::delay(800);
    double mm = 0;
    for (int i = 0; i < 10; i++) mm += lift::claw_distance_in() * 25.4, pros::delay(50);
    add("P,%.1f,%.2f,%.0f", h, lift::raw_angle(), mm / 10);
    save();
  }
  add("E,done");
  save();
  say("DONE. send file", pros::usd::is_installed() ? "SD: test.txt" : "laptop+tap scr");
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

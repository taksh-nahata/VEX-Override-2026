// made by tools/planner.html. Save over src/planned.cpp, upload, pick "Planned" on the Brain.
// PLAN {"v":2,"color":"red","start":{"x":62.4,"y":8.4,"h":270},"preload":false,"toggle":false,"robot":{"reach":8.56,"sdeep":1.5,"pdeep":6,"buf":0.5},"steps":[]}
#include "main.h"

extern const align::Pose planned_start = {62.4, 8.4, 270};
extern const toggles::Color planned_color = toggles::RED;

namespace {   // ===== TOURNAMENT DAY: change these, upload, run =====
[[maybe_unused]] constexpr int TURN_SPEED = 100;
}  // namespace

void planned_auton() {
  align::start();
  auton::tight_stops(true);
  auton::fast_stops();
}

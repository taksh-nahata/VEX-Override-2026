#include "main.h"
#include <cmath>

namespace livemap {

// THE FIELD ON THE BRAIN SCREEN while you record (Y). The field is the real EZPATH picture of it (fieldimg.cpp, tools/make_fieldimg.py), 144 in
// drawn as 232 px on the left, the text is on the right. The green line is where the odom thinks the robot went, the white rectangle is the robot
// now (its outline from the CAD, with a line out of the front). The odom starts at 0, 0, 0 on a recording, so the map needs the start pose on the field: align::field_start() (the selected auton's start,
// or what the wall sensors measure). With neither, it starts at the field center and says so. The screen keeps what is drawn, so only new path is added.
constexpr double PI = 3.14159265358979;
extern const int FIELD_PX;
extern const std::uint16_t FIELD_565[];
constexpr double S = 232.0 / 144.0;        // px per inch
constexpr int FX = 4, FY = 4;              // top left corner of the field on the screen
constexpr double HALF = 72;                // the drawn field is 144 in (tiles go to the outside of the walls)
constexpr int PANEL_X = 245;

constexpr std::uint32_t BG = 0x00000000, TRACE = 0x0030E070, ROBOT = 0x00FFFFFF, TEXT = 0x00DDDDDD;

int px(double fx) { return FX + static_cast<int>(std::lround((fx + HALF) * S)); }
int py(double fy) { return FY + static_cast<int>(std::lround((HALF - fy) * S)); }

bool was_pending = false;
int drawn = 0;                      // rows of the path already on the screen
align::Pose start = {0, 0, 0};      // the field pose the odom's 0, 0, 0 is
bool start_known = false, auton_has_start = false;
int mark_x = -1, mark_y = -1;       // where the marker is drawn now (-1 = none)
double mark_h = 0;
std::uint32_t last_text = 0;

// recording frame (x right, y forward, heading clockwise from forward, start = 0, 0, 0) to the field frame
void to_field(double x, double y, double th, double& fx, double& fy, double& fh) {
  double h = start.h * PI / 180;
  fx = start.x + x * std::cos(h) + y * std::sin(h);
  fy = start.y - x * std::sin(h) + y * std::cos(h);
  fh = start.h + th;
}

// puts the field picture back in a rectangle of the screen (x0..x1, y0..y1 in screen pixels, at most 48 wide)
void blit(int x0, int y0, int x1, int y1) {
  x0 = std::max(x0, FX); y0 = std::max(y0, FY);
  x1 = std::min(x1, FX + FIELD_PX - 1); y1 = std::min(y1, FY + FIELD_PX - 1);
  if (x1 < x0 || y1 < y0) return;
  static std::uint32_t buf[48 * 48];
  int w = x1 - x0 + 1, h = y1 - y0 + 1;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      std::uint16_t c = FIELD_565[(y0 - FY + y) * FIELD_PX + (x0 - FX + x)];
      // 565 to 0x00RRGGBB, each channel stretched to 8 bits and dimmed to 60% so the green path and the white robot stand out
      std::uint32_t r = (c >> 11) * 255 / 31, g = (c >> 5 & 63) * 255 / 63, b = (c & 31) * 255 / 31;
      buf[y * w + x] = (r * 6 / 10) << 16 | (g * 6 / 10) << 8 | (b * 6 / 10);
    }
  pros::screen::copy_area(x0, y0, x1, y1, buf, w);
}

void field() {
  pros::screen::set_eraser(BG);
  pros::screen::erase();
  for (int y = FY; y < FY + FIELD_PX; y += 8)
    for (int x = FX; x < FX + FIELD_PX; x += 48) blit(x, y, x + 47, y + 7);
}

// the path is 2 px wide so it can be seen on the picture (the pen is set to TRACE before)
void trace_line(int x0, int y0, int x1, int y1) {
  pros::screen::draw_line(x0, y0, x1, y1);
  pros::screen::draw_line(x0 + 1, y0, x1 + 1, y1);
  pros::screen::draw_line(x0, y0 + 1, x1, y1 + 1);
}

struct Pt { int x, y; };

// the robot's outline from the CAD (convex hull on the floor, inches right / forward of the drivetrain center): the 13.5 x 15 frame, the rear hardware
// block out to 8.6 in each side and back, and the claw nub that reaches 9.56 in ahead
constexpr int HULL_N = 12;
constexpr double HULL[HULL_N][2] = {{-8.62, -8.3}, {-2.2, -8.62}, {2.28, -8.62}, {8.62, -8.3}, {8.62, -5.45}, {6.75, 7.49},
                                    {1.16, 9.5}, {0.82, 9.56}, {-0.68, 9.56}, {-1.03, 9.5}, {-6.75, 7.49}, {-8.62, -5.45}};
constexpr double NOSE = 9.56 + 4;   // the heading line sticks out this far

// the outline's corners on the screen, and the nose
void robot_pts(int cx, int cy, double heading, Pt* c, Pt& nose) {
  double h = heading * PI / 180, sn = std::sin(h), cs = std::cos(h);
  for (int k = 0; k < HULL_N; k++) {   // x right, y forward in the robot, heading clockwise
    double rx = HULL[k][0] * cs + HULL[k][1] * sn, ry = -HULL[k][0] * sn + HULL[k][1] * cs;
    c[k] = {cx + static_cast<int>(std::lround(rx * S)), cy - static_cast<int>(std::lround(ry * S))};
  }
  nose = {cx + static_cast<int>(std::lround(NOSE * sn * S)), cy - static_cast<int>(std::lround(NOSE * cs * S))};
}

void marker(int x, int y, double heading) {
  Pt c[HULL_N], nose;
  robot_pts(x, y, heading, c, nose);
  pros::screen::set_pen(ROBOT);
  for (int k = 0; k < HULL_N; k++) pros::screen::draw_line(c[k].x, c[k].y, c[(k + 1) % HULL_N].x, c[(k + 1) % HULL_N].y);
  pros::screen::draw_line(x, y, nose.x, nose.y);
  pros::screen::fill_circle(x, y, 2);
}

void text(double ox, double oy, double oh) {
  double fx, fy, fh;
  to_field(ox, oy, oh, fx, fy, fh);
  fh = std::fmod(std::fmod(fh, 360) + 360, 360);
  pros::screen::set_pen(TEXT);
  pros::screen::set_eraser(BG);
  int line = 0;
  auto row = [&](const char* fmt, double a, double b, double c) {
    pros::screen::print(TEXT_SMALL, PANEL_X, 8 + 16 * line++, fmt, a, b, c);
  };
  pros::screen::print(TEXT_MEDIUM, PANEL_X, 4, recorder::recording() ? "RECORDING        " : "STOPPED          ");
  line = 2;
  row("%.1f s   %.0f rows             ", recorder::rows_stored() / 20.0, recorder::rows_stored(), 0);
  row("field  x %.1f  y %.1f         ", fx, fy, 0);
  row("facing %.0f deg                ", fh, 0, 0);
  row("odom   x %.1f  y %.1f         ", ox, oy, 0);
  pros::screen::print(TEXT_SMALL, PANEL_X, 8 + 16 * ++line, auton_has_start ? "start: the auton list     " : "start: the default spot    ");
  pros::screen::print(TEXT_SMALL, PANEL_X, 8 + 16 * ++line, "(wall sensors refine it)   ");
  pros::screen::print(TEXT_SMALL, PANEL_X, 8 + 16 * (line += 2), recorder::recording() ? "R1 + R2 = stop recording " : "tap screen = print       ");
  pros::screen::print(TEXT_SMALL, PANEL_X, 8 + 16 * ++line, recorder::recording() ? "                           " : "R1 + R2 = record again    ");
}

bool active() { return recorder::pending(); }

void draw() {
  int n = recorder::rows_stored();
  if (!was_pending || n < drawn) {   // a new recording: draw the field, find where the start is
    was_pending = true;
    drawn = 0;
    mark_x = -1;
    auton_has_start = std::isfinite(align::expected.x);
    start_known = align::field_start(start);   // the auton's start, or the default one, refined by the wall sensors
    if (!start_known) start = {0, 0, 0};
    field();
  }
  double x, y, th, fx, fy, fh, lx, ly, lh;
  double lx0 = 0, ly0 = 0;
  // the path: every row since the last frame, a line from the row before it
  if (drawn > 0 && recorder::row_pose(drawn - 1, x, y, th)) to_field(x, y, th, lx0, ly0, lh);
  else to_field(0, 0, 0, lx0, ly0, lh);
  pros::screen::set_pen(TRACE);
  for (int i = drawn; i < n; i++) {
    if (!recorder::row_pose(i, x, y, th)) break;
    to_field(x, y, th, fx, fy, fh);
    trace_line(px(lx0), py(ly0), px(fx), py(fy));
    lx0 = fx;
    ly0 = fy;
    drawn = i + 1;
  }
  // the robot now: if recording it is the live odom, after stopping the last row
  double ox = chassis.odom_x_get(), oy = chassis.odom_y_get(), oh = chassis.odom_theta_get();
  if (!recorder::recording() && recorder::row_pose(n - 1, x, y, th)) { ox = x; oy = y; oh = th; }
  to_field(ox, oy, oh, fx, fy, fh);
  int nx = px(fx), ny = py(fy);
  if (mark_x >= 0) {   // take the old robot off: put the picture back under it, then the path that was there
    constexpr int R = 23;
    int bx0 = mark_x - R, by0 = mark_y - R, bx1 = mark_x + R, by1 = mark_y + R;
    blit(bx0, by0, bx1, by1);
    pros::screen::set_pen(TRACE);
    double ax, ay, at, bx, by, bt, p, q, r, p2, q2;
    for (int i = 1; i < drawn; i++) {
      if (!recorder::row_pose(i - 1, ax, ay, at) || !recorder::row_pose(i, bx, by, bt)) break;
      to_field(ax, ay, at, p, q, r);
      to_field(bx, by, bt, p2, q2, r);
      int x0 = px(p), y0 = py(q), x1 = px(p2), y1 = py(q2);
      if (std::max(x0, x1) < bx0 || std::min(x0, x1) > bx1 || std::max(y0, y1) < by0 || std::min(y0, y1) > by1) continue;
      trace_line(x0, y0, x1, y1);
    }
  }
  mark_x = nx;
  mark_y = ny;
  mark_h = fh;
  marker(mark_x, mark_y, mark_h);
  if (pros::millis() - last_text > 200) {
    last_text = pros::millis();
    text(ox, oy, oh);
  }
}

}  // namespace livemap

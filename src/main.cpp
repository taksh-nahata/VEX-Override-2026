#include "main.h"

ez::Drive chassis(
    {PORT_DRIVE_LF, PORT_DRIVE_LB},  // left
    {PORT_DRIVE_RF, PORT_DRIVE_RB},  // right
    PORT_IMU,
    2.75,        // wheel diameter, inches
    600,         // cartridge rpm
    48.0 / 36.0  // wheel gear / motor gear
);

ez::tracking_wheel horizontal_tracker(PORT_ODOM_HORIZONTAL, ODOM_HORIZONTAL_WHEEL_DIAMETER, ODOM_HORIZONTAL_OFFSET);
ez::tracking_wheel vertical_tracker(PORT_ODOM_VERTICAL, ODOM_VERTICAL_WHEEL_DIAMETER, ODOM_VERTICAL_OFFSET);

// auton selector, LEFT/RIGHT on the controller
struct AutonOption {
  const char* name;
  void (*fn)();
  toggles::Color color = toggles::RED;   // the toggle color this auton flips to. change it to BLUE for a blue auton
};
AutonOption auton_options[] = {
    {"New auton 1", new_auton_1, toggles::BLUE},
    {"Cup+Goal R 10pts", auton_button_1},             // currently gets 18 pts: one pin and one cup
    {"Cup+Goal L 10pts", auton_button_1_other_side},  // same just reversed
    {"Skills", skills_auton},                         // 38 pts currently
    {"Skills R 20pts", auton_right_skills},           // 20 pts currently
    {"Skills L 20pts", auton_left_skills},            // mirror of the right one
};
constexpr int AUTON_COUNT = sizeof(auton_options) / sizeof(auton_options[0]);
int auton_index = 0;

// runs the picked auton. the toggle color for it comes from the list above
void run_selected_auton() {
  auton::alliance = auton_options[auton_index].color;
  toggles::set_color(auton::alliance);
  auton_options[auton_index].fn();
}

void cycle_auton_selection() {
  int step = 0;
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) step = -1;
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) step = 1;
  if (step == 0) return;
  auton_index = (auton_index + step + AUTON_COUNT) % AUTON_COUNT;
  master.print(0, 0, "%-15s", auton_options[auton_index].name);  // controller line is 15 chars
}

double level_tilt = 0;  // tilt when sitting flat, the imu isn't perfectly level

void initialize() {
  chassis.opcontrol_curve_default_set(2.1, 4.3);
  if (ODOM_PODS_ON) {
    chassis.odom_tracker_back_set(&horizontal_tracker);
    chassis.odom_tracker_left_set(&vertical_tracker);  // it is left of center
    horizontal_tracker.distance_to_center_flip_set(ODOM_H_FLIP);
    vertical_tracker.distance_to_center_flip_set(ODOM_V_FLIP);
  }
  default_constants();
  chassis.initialize();
  level_tilt = chassis.imu.get_roll();  // robot has to boot flat

  lift::initialize();
  claw::initialize();
  toggles::initialize();

  master.print(0, 0, "%-15s", auton_options[auton_index].name);
}

void disabled() {
  while (true) {
    cycle_auton_selection();
    pros::delay(50);
  }
}

void competition_initialize() {}

void autonomous() {
  chassis.pid_targets_reset();
  chassis.drive_sensor_reset();
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);
  run_selected_auton();
}

// split arcade with anti tip. forward/back ramps slower the higher the lift is,
// turns get slower, and the wheels drive into a lean to catch it
void drive_with_anti_tip() {
  constexpr double LIFT_TOP_DEG = 97.7;    // lift position at the top
  constexpr double RAMP_MS_AT_TOP = 400;   // 0 to full speed time with the lift at the top
  constexpr double TURN_CUT_AT_TOP = 0.4;  // turns are 40% slower at the top
  constexpr double LEAN_DEADBAND_DEG = 3;  // ignore leans smaller than this
  constexpr double BALANCE_GAIN = 8;       // speed per degree of lean
  constexpr int BALANCE_SIGN = -1;         // roll goes up when the nose goes up (measured), and then it has to drive backward
  constexpr bool LEAN_PUSH_ON = true;      // set false if it ever drives by itself
  constexpr bool STRAIGHT_HOLD_ON = false;  // turn this on to keep it straight with no turn input
  constexpr double HOLD_GAIN = 2.5;        // turn power per degree off the held heading
  constexpr double HOLD_MAX = 30;          // most the straight-hold can turn
  constexpr int HOLD_SETTLE_MS = 150;      // wait this long after the turn stick is released before holding
  constexpr int HOLD_MIN_STICK = 10;       // below this forward/back stick it doesn't hold

  auto stick = [](pros::controller_analog_e_t axis) {
    int v = master.get_analog(axis);
    return std::abs(v) < 5 ? 0 : v;  // joystick deadband
  };
  double fwd = chassis.opcontrol_curve_left(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y));
  double turn = chassis.opcontrol_curve_right(stick(pros::E_CONTROLLER_ANALOG_RIGHT_X));
  double lift_t = std::clamp(lift::position() / LIFT_TOP_DEG, 0.0, 1.0);  // 0 is down, 1 is top

  double ramp_ms = lift_t * RAMP_MS_AT_TOP;
  double step = ramp_ms < ez::util::DELAY_TIME ? 254 : 127.0 * ez::util::DELAY_TIME / ramp_ms;
  static double fwd_now = 0;
  fwd_now += std::clamp(fwd - fwd_now, -step, step);

  turn *= 1 - TURN_CUT_AT_TOP * lift_t;

  // keeps it straight when driving with no turn input, any turn on the stick turns it off
  static bool holding = false;
  static double hold_heading = 0;
  static std::uint32_t straight_since = 0;
  double heading = chassis.imu.get_heading();
  if (stick(pros::E_CONTROLLER_ANALOG_RIGHT_X) != 0 || std::abs(stick(pros::E_CONTROLLER_ANALOG_LEFT_Y)) < HOLD_MIN_STICK ||
      !std::isfinite(heading)) {
    holding = false;
    straight_since = pros::millis();
  } else if (!holding && pros::millis() - straight_since > HOLD_SETTLE_MS) {
    holding = true;
    hold_heading = heading;
  }
  if (STRAIGHT_HOLD_ON && holding) {
    double err = hold_heading - heading;
    while (err > 180) err -= 360;
    while (err < -180) err += 360;
    turn += std::clamp(err * HOLD_GAIN, -HOLD_MAX, HOLD_MAX);
  }

  // imu is sideways so roll is the forward/back tilt
  double tilt = chassis.imu.get_roll() - level_tilt;
  double lean = std::fabs(tilt) - LEAN_DEADBAND_DEG;
  double push = LEAN_PUSH_ON && lean > 0 ? BALANCE_SIGN * (tilt > 0 ? 1 : -1) * lean * BALANCE_GAIN * lift_t : 0;

  pros::screen::print(TEXT_MEDIUM, 4, "anti-tip: lift %.0f%%  push %.0f        ", lift_t * 100, push);
  chassis.drive_set(std::clamp(fwd_now + turn + push, -127.0, 127.0), std::clamp(fwd_now - turn + push, -127.0, 127.0));
}

// brain screen for testing
void debug_screen() {
  pros::screen::print(TEXT_MEDIUM, 0, "odom H %.2f  V %.2f in        ", horizontal_tracker.get(), vertical_tracker.get());
  pros::screen::print(TEXT_MEDIUM, 1, "lift mA: %d  pos: %.1f  raw: %.1f        ", lift::current_ma(), lift::position(),
                      lift::raw_angle());
  pros::screen::print(TEXT_MEDIUM, 2, "pitch/roll: %.1f / %.1f        ", chassis.imu.get_pitch(), chassis.imu.get_roll());
  pros::screen::print(TEXT_MEDIUM, 3, "claw distance: %.2f in        ", lift::claw_distance_in());
  pros::screen::print(TEXT_MEDIUM, 5, "claw: %s  %d mA  %d rpm        ", claw::state_name(), claw::current_ma(), claw::velocity_rpm());
  pros::screen::print(TEXT_MEDIUM, 6, "last close: peak %d mA  %s        ", claw::peak_ma(), claw::gripped() ? "GRIPPED" : "no grip yet");
  pros::screen::print(TEXT_MEDIUM, 7, "heading %.1f  drive in L %.1f R %.1f        ", chassis.imu.get_heading(),
                      chassis.drive_sensor_left(), chassis.drive_sensor_right());
  pros::screen::print(TEXT_MEDIUM, 8, "toggle %s L %.0f/%d R %.0f/%d        ", toggles::target_name(), toggles::hue_left(),
                      toggles::prox_left(), toggles::hue_right(), toggles::prox_right());
  // drive motor temperatures in C. at 55 the motors start cutting their power, which makes the drivetrain pull to one side
  pros::screen::print(TEXT_MEDIUM, 9, "temps C  LF %.0f LB %.0f RF %.0f RB %.0f   ", pros::c::motor_get_temperature(std::abs(PORT_DRIVE_LF)),
                      pros::c::motor_get_temperature(std::abs(PORT_DRIVE_LB)), pros::c::motor_get_temperature(std::abs(PORT_DRIVE_RF)),
                      pros::c::motor_get_temperature(std::abs(PORT_DRIVE_RB)));
}

void opcontrol() {
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_COAST);

  while (true) {
    cycle_auton_selection();
    debug_screen();
    drive_with_anti_tip();

    // runs the selected auton for testing, only when not plugged into a field or comp switch
    if (!pros::competition::is_connected() && master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      master.print(2, 0, "RUNNING AUTON");
      run_selected_auton();
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) claw::toggle();
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) claw::open();  // hold Y to keep releasing, to test what the release needs

    // toggles: X picks red or blue, L2 runs both toggle motors until their color sensors see it, hold UP turns the right one by hand
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      toggles::next_color();
      master.print(1, 0, "toggle: %-6s", toggles::target_name());
    }
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) toggles::run();   // automatic flip to the picked color
    toggles::spin_right(master.get_digital(pros::E_CONTROLLER_DIGITAL_UP));              // hold UP: right toggle motor by hand

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      lift::go_to_cup_and_pin();
      claw::close();
      master.print(2, 0, "CUP + PIN      ");
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      lift::go_to_pin();
      claw::close();
    }

    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
      lift::update(127);
    } else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
      lift::update(-127);
    } else {
      lift::update(0);
    }

    pros::delay(ez::util::DELAY_TIME);
  }
}

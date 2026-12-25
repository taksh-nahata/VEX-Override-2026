#include "main.h"

ez::Drive chassis(
    {PORT_DRIVE_LF, PORT_DRIVE_LB},  // left
    {PORT_DRIVE_RF, PORT_DRIVE_RB},  // right
    PORT_IMU,
    2.75,        // wheel diameter, inches
    450          // wheel rpm (600 rpm cartridge x 36/48 gears). ONLY the wheel rpm: passing 600 too read it as a 450:1 ratio, and pid_drive_set never stopped
);

ez::tracking_wheel horizontal_tracker(PORT_ODOM_HORIZONTAL, ODOM_HORIZONTAL_WHEEL_DIAMETER, ODOM_HORIZONTAL_OFFSET);
ez::tracking_wheel vertical_tracker(PORT_ODOM_VERTICAL, ODOM_VERTICAL_WHEEL_DIAMETER, ODOM_VERTICAL_OFFSET);

// auton selector, LEFT/RIGHT on the controller
struct AutonOption {
  const char* name;
  void (*fn)();
  toggles::Color color = toggles::RED;   // the toggle color this auton flips to
  align::Pose start = {NAN, NAN, NAN};    // where it starts on the field (x, y, heading), for the wall-sensor alignment. path_to_auton.py prints it
};
void driver_skills_noop() {}   // "Driver skills": no autonomous, the difference is at the start of opcontrol
AutonOption auton_options[] = {
    {"Left 3pin blue", tenth_auton, toggles::BLUE, {62.4, 8.4, 270.0}},   // the competition autons: same path, the color is the toggle it flips to (names fit the 15-char controller line)
    {"Left 3pin red", tenth_auton, toggles::RED, {62.4, 8.4, 270.0}},
    {"Right 3pin red", eleventh_auton, toggles::RED, {62.4, -10.4, 270.0}},
    {"Right 3pin blue", eleventh_auton, toggles::BLUE, {62.4, -10.4, 270.0}},
    {"Driver skills", driver_skills_noop, toggles::RED},   // pick this one for driver skills: opcontrol starts by toggling to red and raising the lift to preset B + 0.5 in
    {"Planned", planned_auton, planned_color, planned_start},   // whatever tools/planner.html last saved
    {"Planned skills", planned_skills_auton, planned_skills_color, planned_skills_start},
    {"Skills 1", skills_auton, toggles::RED, {62.4, 8.4, 270.0}},   // 60 s skills: 3 scores like the left auton, then matchloads from the corner
    {"TEST", test_auton},   // src/testbot.cpp: press DOWN and follow the controller screen
};
constexpr int AUTON_COUNT = sizeof(auton_options) / sizeof(auton_options[0]);
int auton_index = 0;

// runs the picked auton. the toggle color for it comes from the list above
void run_selected_auton() {
  auton::alliance = auton_options[auton_index].color;
  align::expected = auton_options[auton_index].start;
  toggles::set_color(auton::alliance);
  default_constants();   // a planned auton changes speed ramp and stops, the next auton starts from the normal ones again
  {
    char hb[96];
    std::printf("HEALTH %s\n", sensorcheck::check(hb, sizeof hb) ? hb : "OK");   // a dead sensor shows up in the log of every run
  }
  auton::lift_when_cancel();   // no waiting lift trigger from an earlier run can fire in this one
  lift::trace(true);
  auton_options[auton_index].fn();
  lift::trace(false);
  auton::lift_when_cancel();
  align::track(false);
  align::snap_end();
  recorder::replay_end();
}

void cycle_auton_selection() {
  int step = 0;
  bool chord = master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT) && master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);   // LEFT+RIGHT is the lift-limit macro, not a selection
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) step = -1;
  if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) step = 1;
  if (step == 0 || chord) return;
  auton_index = (auton_index + step + AUTON_COUNT) % AUTON_COUNT;
  master.print(0, 0, "%-15s", auton_options[auton_index].name);  // controller line is 15 chars
}

double level_tilt = 0;  // tilt when sitting flat, the imu isn't perfectly level

void debug_screen();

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
  level_tilt = chassis.imu->get_roll();  // robot has to boot flat

  lift::initialize();
  claw::initialize();
  toggles::initialize();
  align::initialize();
  recorder::initialize();

  // draws the Brain screen in every mode (disabled, auton, driver), so you can always see the program is alive: the bottom line has the mode,
  // the selected auton, a spinner that keeps turning, and the seconds since boot. if the spinner stops, the program has frozen.
  static pros::Task status([] {
    int n = 0;
    while (true) {
      if (livemap::active()) {   // a recording (Y): the field map with the path as it is driven. it ends when the recording has been printed
        align::expected = auton_options[auton_index].start;
        livemap::draw();
        pros::delay(100);
        continue;
      }
      debug_screen();
      if (align::installed() && !pros::competition::is_autonomous()) {   // how to nudge the robot onto the selected auton's start (the auton itself prints its own result here)
        char buf[64];
        align::expected = auton_options[auton_index].start;
        align::line(buf, sizeof buf);
        pros::screen::print(TEXT_MEDIUM, 2, "%s", buf);
      }
      const char* mode = pros::competition::is_disabled() ? "DISABLED" : pros::competition::is_autonomous() ? "AUTON   " : "DRIVER  ";
      pros::screen::print(TEXT_MEDIUM, 11, "%c %s %s  %-16s up %ds     ", "|/-\\"[n++ % 4], mode, pros::competition::is_connected() ? "FIELD" : "     ",
                          auton_options[auton_index].name, static_cast<int>(pros::millis() / 1000));
      pros::delay(100);
    }
  });

  master.print(0, 0, "%-15s", auton_options[auton_index].name);
}

void disabled() {
  auton::lift_when_cancel();   // a field "disable" kills the auton mid-run: end its replay log so it is saved
  align::track(false);
  lift::stop();         // or driver control starts with the lift still going to the auton's last height
  lift::trace(false);
  recorder::replay_end();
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
  double heading = chassis.imu->get_heading();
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
  double tilt = chassis.imu->get_roll() - level_tilt;
  if (!std::isfinite(tilt)) tilt = 0;   // an unplugged IMU reads infinity: the lean push must not drive the robot off
  double lean = std::fabs(tilt) - LEAN_DEADBAND_DEG;
  double push = LEAN_PUSH_ON && lean > 0 ? BALANCE_SIGN * (tilt > 0 ? 1 : -1) * lean * BALANCE_GAIN * lift_t : 0;

  if (!align::installed() && !livemap::active()) pros::screen::print(TEXT_MEDIUM, 4, "anti-tip: lift %.0f%%  push %.0f        ", lift_t * 100, push);   // row 4 is the alignment line when the wall sensors are on
  chassis.drive_set(std::clamp(fwd_now + turn + push, -127.0, 127.0), std::clamp(fwd_now - turn + push, -127.0, 127.0));
}

// brain screen for testing
void debug_screen() {   // one labeled fact per row, plain words. row 2 is the start alignment (the auton prints its result there), row 11 is the status line
  char hb[64];
  int bad = sensorcheck::check(hb, sizeof hb);
  double temp = 0;
  for (int p : {PORT_DRIVE_LF, PORT_DRIVE_LB, PORT_DRIVE_RF, PORT_DRIVE_RB}) temp = std::fmax(temp, pros::c::motor_get_temperature(std::abs(p)));   // at 55 C the motors cut power and the drivetrain pulls to one side
  pros::screen::print(TEXT_MEDIUM, 0, "AUTON: %-20s                    ", auton_options[auton_index].name);
  pros::screen::print(TEXT_MEDIUM, 1, "SELF-CHECK: %-44s", bad ? hb : "all sensors ok");
  pros::screen::print(TEXT_MEDIUM, 3, "ROBOT AT: x %.1f  y %.1f  facing %.0f deg      ", chassis.odom_x_get(), chassis.odom_y_get(), chassis.odom_theta_get());
  if (lift::is_homing()) pros::screen::print(TEXT_MEDIUM, 4, "LIFT: %.1f in (%s), going to %.1f in     ", lift::claw_distance_in(), lift::on_rotation() ? "rot" : "BACKUP", lift::target());
  else pros::screen::print(TEXT_MEDIUM, 4, "LIFT: %.1f in (%s), holding              ", lift::claw_distance_in(), lift::on_rotation() ? "rot" : "BACKUP");
  pros::screen::print(TEXT_MEDIUM, 5, "CLAW: %s, %s              ", claw::state_name(), claw::gripped() ? "holding something" : "empty");
  pros::screen::print(TEXT_MEDIUM, 6, "RECORDER: %s  %d rows (%.1f s)        ", recorder::recording() ? "RECORDING" : recorder::replaying() ? "logging replay" : recorder::busy() ? "PRINTING" : recorder::replay_not_logged() ? "replay not logged" : "tap screen = print", recorder::rows_stored(), recorder::rows_stored() / 20.0);
  pros::screen::print(TEXT_MEDIUM, 7, "TILT: pitch %.1f  roll %.1f  (heading %.0f)      ", chassis.imu->get_pitch(), chassis.imu->get_roll(), chassis.imu->get_heading());
  pros::screen::print(TEXT_MEDIUM, 8, "TOGGLE GOAL: %s                    ", toggles::target_name());
  pros::screen::print(TEXT_MEDIUM, 9, "DRIVE MOTORS: hottest %.0f C     BATTERY %.0f%%      ", temp, pros::battery::get_capacity());
}

void opcontrol() {
  chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);   // active brakes while driving
  toggles::set_color(toggles::RED);   // driver control is always red (an auton leaves it on its own color)

  if (auton_options[auton_index].fn == driver_skills_noop) {   // the driver skills program: starts already toggling to red, lift at preset B (3.6) + 0.5 in
    toggles::run();
    lift::go_to_height(4.1);
  }
  while (true) {
    cycle_auton_selection();
    drive_with_anti_tip();

    // runs the selected auton for testing, only when not plugged into a field or comp switch
    // DOWN while recording: a wall sensor reading (mark), not the auton. the sensors only log in the half second after it, 1 s later, so nobody's legs are in them
    if (recorder::recording() && master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      recorder::mark();
      master.rumble(".");
    }
    if (recorder::mark_taken()) master.rumble("..");   // the reading is in
    if (!recorder::recording() && !pros::competition::is_connected() && master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
      master.print(2, 0, "RUNNING AUTON");
      std::uint32_t t0 = pros::millis();
      bool stopped = false;
      {   // the exact code a match runs (brakes on HOLD, sensors reset), so a test at home is the same as at a comp. in its own task so Y can stop it
        static volatile bool auton_done;   // the task says when it is finished: get_state() of a finished task is not reliable
        auton_done = false;
        pros::Task run([] { autonomous(); auton_done = true; });
        while (!auton_done) {
          if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {   // STOP: only the auton ends, the program keeps running and the replay log is still saved
            stopped = true;
            run.remove();                 // the auton itself
            auton::lift_when_cancel();    // armed lift / claw triggers
            if (toggles::running()) toggles::run();   // a toggle flip in progress
            chassis.pid_targets_reset();
            chassis.drive_set(0, 0);
            claw::stop();                 // the claw and the lift stay where they are, the driver has them again
            lift::stop();
            recorder::replay_end();
            align::track(false);
            testbot::stop();
            lift::trace(false);           // or it keeps printing and drowns the next recording print
            master.print(2, 0, "STOPPED       ");
            while (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) pros::delay(20);
            break;
          }
          pros::delay(20);
        }
      }
      chassis.drive_brake_set(pros::E_MOTOR_BRAKE_HOLD);   // active brakes while driving
      double secs = (pros::millis() - t0) / 1000.0;
      if (!stopped && auton_options[auton_index].fn != test_auton) master.print(2, 0, "AUTON %.1f s %s", secs, secs > 15 ? "TOO LONG" : "ok");   // a match stops it at 15 s, a test at home does not
    }

    // R1 + R2 together: start / stop recording the robot's path (printed over USB when you stop, tools/path_to_auton.py turns it into auton code)
    // (the lift ignores R1 / R2 while both are held, see below). LEFT + R1 + R2: print the last recording again
    static bool rec_was = false, rec_rumble = false, rec_text = false, rec_chord_was = false;
    static std::uint32_t rec_at = 0;
    bool rec_chord = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) && master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
    if (rec_chord && !rec_chord_was) {
      if (master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT)) recorder::resend();
      else recorder::toggle();
    }
    rec_chord_was = rec_chord;
    if (recorder::recording() != rec_was) {
      rec_was = recorder::recording();
      rec_rumble = rec_text = true;
    }
    // the controller takes one command per ~50 ms and drops the rest, so the buzz and the text take turns
    if ((rec_rumble || rec_text) && pros::millis() - rec_at > 100) {
      if (rec_rumble) master.rumble(rec_was ? "-" : "..");   // long buzz = started, two short = stopped (tap the brain screen to print it)
      else master.print(2, 0, rec_was ? "RECORDING      " : "REC STOPPED    ");
      (rec_rumble ? rec_rumble : rec_text) = false;
      rec_at = pros::millis();
    }

    // LEFT + RIGHT together: lift limits off, press both again: back on
    static bool chord_was = false;
    bool chord_now = master.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT) && master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
    if (chord_now && !chord_was) {
      lift::toggle_limits();
      master.print(2, 0, lift::limits_enabled() ? "LIFT LIMITS ON  " : "LIFT LIMITS OFF ");
    }
    chord_was = chord_now;

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1)) claw::toggle();

    // toggles: L2 runs both toggle motors until their color sensors see red (always red in driver control), hold UP turns the right one by hand
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2)) {
      lift::go_to_height(4.1);   // preset B (3.6) + 0.5 in while toggling
      toggles::set_color(toggles::RED);
      toggles::run();
    }
    toggles::spin_right(master.get_digital(pros::E_CONTROLLER_DIGITAL_UP));              // hold UP: right toggle motor by hand

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
      lift::go_to_cup_and_pin();
      claw::close();
      claw::close_now();   // A / B / X / Y: cuts a running open short (it runs longer the higher the lift was) and starts closing right away
      master.print(2, 0, "CUP + PIN      ");
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
      lift::go_to_pin();
      claw::close();
      claw::close_now();   // A / B / X / Y: cuts a running open short (it runs longer the higher the lift was) and starts closing right away
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
      lift::go_to_height(6.5);
      claw::close();
      claw::close_now();   // A / B / X / Y: cuts a running open short (it runs longer the higher the lift was) and starts closing right away
    }

    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
      lift::go_to_extract_pin();
      claw::close();
      claw::close_now();   // A / B / X / Y: cuts a running open short (it runs longer the higher the lift was) and starts closing right away
    }

    bool lift_up = master.get_digital(pros::E_CONTROLLER_DIGITAL_R1) && !rec_chord;
    bool lift_down = !lift_up && !rec_chord && master.get_digital(pros::E_CONTROLLER_DIGITAL_R2);   // by hand, not a preset
    if (lift_up) lift::update(127);
    else if (lift_down) lift::update(-76);   // R2 lowers at 60% speed. the presets (A, B, X, Y) still go down at full speed
    else lift::update(0);

    pros::delay(ez::util::DELAY_TIME);
  }
}

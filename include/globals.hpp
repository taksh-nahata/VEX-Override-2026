#pragma once

// all ports in one place, flip a DIR_ to reverse something
// NEW ROBOT (rebuild). 1 R lift, 2 LF drive, 3 down distance, 4 lift rotation, 5 L lift, 6 claw, 7 radio,
// 10 RB drive, 11 L toggle, 12 L toggle color, 13 RF drive, 14 horizontal odom, 15 R toggle color, 16 LB drive,
// 17 vertical odom, 18 IMU, 20 R toggle

// drivetrain. DIR_ is -1 when clockwise (positive) drives that wheel backward
constexpr int DIR_DRIVE_LF = -1;  // port 2, counterclockwise goes forward
constexpr int DIR_DRIVE_LB = -1;  // port 16, clockwise goes backward
constexpr int DIR_DRIVE_RF = 1;   // port 13, clockwise goes forward
constexpr int DIR_DRIVE_RB = 1;   // port 10, clockwise goes forward
constexpr int PORT_DRIVE_LF = 2 * DIR_DRIVE_LF;
constexpr int PORT_DRIVE_LB = 16 * DIR_DRIVE_LB;
constexpr int PORT_DRIVE_RF = 13 * DIR_DRIVE_RF;
constexpr int PORT_DRIVE_RB = 10 * DIR_DRIVE_RB;

constexpr int PORT_IMU = 18;

// which way the odom library applies each pod's offset (its "flip" setting). "CHECK OFFSET SIGNS" finds the right ones.
// the library's own default is true for both (it assumes the sideways pod is behind the center and the vertical pod is left of it)
constexpr bool ODOM_H_FLIP = true;
constexpr bool ODOM_V_FLIP = true;

// false: the drivetrain ignores both odom pods (for finding out whether a pod is what is making it act strange)
constexpr bool ODOM_PODS_ON = true;

// forward/back tracking wheel, same wheel as the sideways one, 0.02 in LEFT of the robot's center (spin test 2026-12-25, after the pod was moved)
constexpr int DIR_ODOM_VERTICAL = -1;  // it read negative going forward with +1 (both calibrations ran the +1 build), so flipped
constexpr int PORT_ODOM_VERTICAL = 17 * DIR_ODOM_VERTICAL;
constexpr double ODOM_VERTICAL_WHEEL_DIAMETER = 2.0;  // inches, exactly (the readings were within about 1% of real distance)
constexpr double ODOM_VERTICAL_OFFSET = 0.02;   // inches from center

// sideways tracking wheel
constexpr int DIR_ODOM_HORIZONTAL = -1;  // pushing the robot right increases it (checked)
constexpr int PORT_ODOM_HORIZONTAL = 14 * DIR_ODOM_HORIZONTAL;
constexpr double ODOM_HORIZONTAL_WHEEL_DIAMETER = 2.0;  // inches, exactly
// offset from the center of the robot, measured by spinning it 8 times
constexpr double ODOM_HORIZONTAL_OFFSET = 0.0;  // PIVOT CHECK: PID turns pivot at the pod (behind 0.01 / 0.00 / 0.01), so odom tracks the pod's spot. Spin test said -4.273.

// lift: positive moves it up. port 5 (left) goes up clockwise, port 1 (right) goes down clockwise
constexpr int DIR_LIFT = -1;    // port 1, right
constexpr int PORT_LIFT = 1 * DIR_LIFT;
constexpr int DIR_LIFT_2 = 1;   // port 5, left
constexpr int PORT_LIFT_2 = 5 * DIR_LIFT_2;
constexpr int DIR_LIFT_ROTATION = -1;  // from the old robot, not checked
constexpr int PORT_LIFT_ROTATION = 4 * DIR_LIFT_ROTATION;

// distance sensor pointing down at the ground, gives the lift height
constexpr int PORT_CLAW_DISTANCE = 3;

// START ALIGNMENT: distance sensors that look at the field walls. Fill in a port (free ones: 8, 9, 19, 21) and where it is on the robot, and
// the start pose gets checked against the walls: the Brain screen tells you how to nudge the robot, and at the start of an auton the odom is
// shifted by whatever error is left, so the path lands where it was recorded. port 0 = not installed (everything else keeps working without them).
// x = inches right of the robot's center, y = inches forward of it, deg = the way the sensor faces: 0 front, 90 right, 180 back, 270 left.
// Two sensors on different walls (say the back one and the side one) give x and y; the heading then stays at what the start says (it is held by
// the robot sitting flat against the wall). Two on the same wall would give the heading instead, from the DIFFERENCE of their readings: 1 degree is
// only 0.1 in of difference per 6 in apart, so they would have to be far apart. Any number from 1 to 3 works. Keep them level, at the height of the wall.
// positions are where each sensor's lens is, measured from the CAD (robot.step, 2026-12-18). back: port 7, left side: port 19, right side: port 21 (robot (3).step, 2026-12-19).
struct AlignSensor { int port; double x, y, deg, z; };   // z: the lens height above the FLOOR (the CAD's z + 1.24, its wheel bottoms are at -1.24): it decides whether a ray passes over the cups (6.48 in) at the walls or hits the pins (3.35 to 9.84 in) (field CAD, 2026-12-19)
constexpr AlignSensor ALIGN_SENSORS[] = {{7, 0.25, -6.91, 180.0, 4.34}, {21, 8.21, -6.54, 90.0, 7.29}, {19, -8.02, -6.60, 270.0, 7.29}};   // back, right side, left side
constexpr int ALIGN_N = sizeof(ALIGN_SENSORS) / sizeof(ALIGN_SENSORS[0]);
constexpr bool WALL_SNAP_ON = false;     // while an auton runs or you record, the odom is pulled toward what the wall sensors say whenever the robot is still. OFF: tools/sim_walls.py shows it makes the odom WORSE (pins at the walls, sensor error 0.5 to 1 in is more than the odom drifts). turn it on only if real runs drift more than about 1.5 in
constexpr double FIELD_HALF_IN = 70.2;   // half the inside wall-to-wall width: 140.4 in portable perimeter, 140.5 in metal (the manual's Appendix A)

// ratcheting claw motor: clockwise closes it
constexpr int DIR_CLAW = 1;
constexpr int PORT_CLAW = 6 * DIR_CLAW;

// toggle motors and the color sensor next to each one (no code uses these yet)
constexpr int DIR_TOGGLE_LEFT = 1;    // port 11, clockwise goes forward
constexpr int DIR_TOGGLE_RIGHT = -1;  // port 20, clockwise goes backward so it is flipped
constexpr int PORT_TOGGLE_LEFT = 11 * DIR_TOGGLE_LEFT;
constexpr int PORT_TOGGLE_RIGHT = 20 * DIR_TOGGLE_RIGHT;
constexpr int PORT_TOGGLE_COLOR_LEFT = 12;
constexpr int PORT_TOGGLE_COLOR_RIGHT = 15;

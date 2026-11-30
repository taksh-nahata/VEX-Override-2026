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

// forward/back tracking wheel, same wheel as the sideways one, 0.431 in LEFT of the robot's center (measured by the spin test)
constexpr int DIR_ODOM_VERTICAL = -1;  // it read negative going forward with +1 (both calibrations ran the +1 build), so flipped
constexpr int PORT_ODOM_VERTICAL = 17 * DIR_ODOM_VERTICAL;
constexpr double ODOM_VERTICAL_WHEEL_DIAMETER = 2.0;  // inches, exactly (the readings were within about 1% of real distance)
constexpr double ODOM_VERTICAL_OFFSET = 0.431;  // inches from center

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

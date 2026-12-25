#pragma once

// Everything you need to write an auton. Every function waits until it is done, so an auton is just a list of lines.
//
// Positions are inches from the start pose: +y is forward, +x is right. Angles are degrees, + is clockwise (turning right).
//
//   auton::start(0, 0, 0);               // where the robot is standing
//   auton::go_to(0, 24);                 // drive to a point
//   auton::flip_toggles();               // flip the toggles to the color of the auton you picked (set in main.cpp)
//   toggles::go_to(toggles::RED);        // or a specific color
//   lift::move_to(12);                   // lift up to 12 in
//   claw::grab();                        // pull in a pin or cup
//   claw::release();                     // let it go

#include "subsystems/claw.hpp"
#include "subsystems/lift.hpp"
#include "subsystems/toggles.hpp"

namespace auton {

void start(double x, double y, double heading_deg);   // call first: tells odom where the robot is standing

void drive(double inches, int speed = 100);           // straight. negative is backward
void turn(double degrees, int speed = 100);           // turn by this much, + is right
void turn_to(double heading_deg, int speed = 100);    // turn to face this heading
void face(double x, double y, int speed = 100);       // turn to face a point on the field

void go_to(double x, double y, int speed = 100);                       // odom: drive forward to a point
void go_to(double x, double y, double heading_deg, int speed = 100);  // same, and end facing this heading
void back_to(double x, double y, int speed = 100);                     // odom: drive backward to a point
// use this instead of go_to(x, y, heading) when it has to end facing a way: the one-motion version spins at the end. this drives to the
// point, and as soon as it is close it hands over to the (well tuned) turn, so it ends facing the heading
void go_to_facing(double x, double y, double heading_deg, int speed = 100, double handover_in = 2.5);

void wait(int ms);
void seat(double x, double y);     // after align::fix() moved the odom: if the robot isn't at x, y after all, goes there (backs off and re-approaches for a sideways miss)
void drive_until_grab(double x, double y);   // waits out a pickup move to x, y, and ends it the moment the claw has the piece
void regrab(double x, double y);
double along(double x, double y);   // inches to the point along the way the robot faces (negative = it is behind)
void square_to(double deg, double x, double y);   // turns square to a wall (within 1 deg), and if the wall sensors say it is off the line through x, y, shuffles back onto it
void ease_in(double x, double y, int fast, int slow);   // straight in to x, y: fast until the last 10 in
void reload(double x, double y);   // a matchload that missed: back off and drive in again   // a missed pickup at x, y: backs off, re-reads the walls, comes in again 2 in deeper
void settle(int max_ms = 800);   // after a move: waits until the robot has really stopped moving (use before lowering the lift or dropping something)
// call right after starting a drive: waits until it has gone travel_in inches (past its speed-up), then starts the lift going (doesn't wait for it).
// the lift's kick shoves the robot, so it is better done while the robot is cruising than while it speeds up or stops
void lift_after(double travel_in, double height);
void fast_stops();   // tight_stops(true), but a blocked robot (pushing on a pin or a goal) counts as arrived after 250 ms instead of 500: run27 lost ~0.5 s at every pin and goal
void lift_when_cancel();
void claw_close_when(double x_in, double y_in);   // like lift_when, for the claw: closes it when the robot passes this spot (the last few inches of a pickup)
void lift_when(double x_in, double y_in, double height, double radius_in = 2.0);   // radius: how close counts as passed. 2 in only fires if the robot goes through the spot; a score's lowering uses the goal point and ~5 in, so a robot that stops short (run25: 2.5 in off, never fired) still lowers   // starts the lift once the robot passes this spot (odom, inches); goes in a background task, so the drive isn't held up. ends with the auton
void tight_stops(bool on);   // true: odom moves quit within 0.5 in (small exit) / 1.5 in (big exit) instead of 1 / 3 in. false = the normal ones (default_constants). run_selected_auton resets it
void wait_for_grab(int timeout_ms = 4000);   // while a move is running: waits until the claw has something, then stops the drive

extern toggles::Color alliance;           // set from the selected auton before it runs
void flip_toggles_async(int timeout_ms = 3000);  // same, in the background
void flip_toggles(int timeout_ms = 3000);  // toggles::go_to(alliance)

}  // namespace auton

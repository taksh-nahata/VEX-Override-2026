#pragma once

namespace toggles {

enum Color { RED, BLUE };

void initialize();
void run();         // L2: both toggle motors run forward until their color sensor sees the target color. Press again to stop
void next_color();  // (not on a button now): red <-> blue
void spin_right(bool on);  // UP held: turns only the right toggle motor forward, by hand
void set_color(Color color);

// how far (motor degrees) it keeps turning after the sensors first see the color, so the toggle flips all the way
void jog(int millivolts);  // for TOGGLE TEST: turns both motors by hand, 0 lets go
void positions(double& left, double& right);  // motor degrees
void set_extra_deg(double deg);
double get_extra_deg();

// for autons: flips both toggles to this color. waits until both sensors see it, or gives up after timeout_ms
void go_to(Color color, int timeout_ms = 3000);
const char* target_name();
bool running();
bool spinning();   // a toggle motor is turning (L2 flip, UP held, or a test jog): the recorder logs it so the converter can add a flip

// for the brain screen, to tune the color ranges. these are from the last time the sensors ran (L2), they don't read otherwise
// reads both sensors with the light on for a moment, for calibration. hue[0]/prox[0] is the left one
void sample(double hue[2], int prox[2]);

double hue_left();
int prox_left();
double hue_right();
int prox_right();

}  // namespace toggles

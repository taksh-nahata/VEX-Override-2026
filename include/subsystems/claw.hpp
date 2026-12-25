#pragma once
#include <cstdint>

namespace claw {

void initialize();

void close();  // keeps pulling in until it grips something (current spike), then stops and the ratchet holds
void close_now();   // cuts a running open() short and starts closing right away (does nothing if the claw is not opening)
void open();   // spins backward for a moment so the pin can drop out
void toggle();
void keep_closing();  // keeps the claw motor running closed after a grab, until the next claw action (open, close, release, grab)
void close_when_pin();  // same as close, there is no pin sensor

bool closed();  // closed and finished gripping

// for autons, these wait until they are done
bool grab(int timeout_ms = 4000);  // pulls in until it stalls on something, or this long at most (then it carries on, the ratchet already has it). true if it gripped
void release();                    // opens long enough to let go
void hold_open();                  // after an open: keeps the claw pushed open (gently) until the next claw action (close, open, grab, release, stop)
void stop();                       // drops whatever it was doing and lets the motor go (the abort button)

// for the brain screen
std::int32_t current_ma();
int velocity_rpm();
std::int32_t peak_ma();  // highest current during the last close
bool gripped();          // the last close has gripped something
bool grabbed();          // fast version, for ending a move early: something is in the claw right now (80 ms of load), long before closed()
const char* state_name();

}  // namespace claw

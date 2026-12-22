#pragma once

namespace recorder {

void initialize();   // starts the logging task
void toggle();       // R1 + R2 together: starts / stops a recording
void resend();       // LEFT + R1 + R2: prints the last recording over USB again (tapping the brain screen does the same)
void replay_begin();   // a generated auton started: records the robot's own run (not if a recording is still waiting to be printed)
void replay_end();     // the auton is over
bool replaying();      // recording an auton run right now
bool replay_not_logged();   // the last auton run could not be logged (a recording was still waiting to be printed)
void mark();         // DOWN while recording: 1 s later (so you can step away) the wall sensors are logged for half a second. stand clear and keep the robot still
bool mark_taken();   // true once after a mark's reading is finished (the controller buzzes)
bool recording();    // recording right now
void event(const char* tag, double a = 0, double b = 0, double c = 0);   // a diagnostic note in the replay log: V,<id>,<ms>,<tag>,<a>,<b>,<c> (x100), after the rows. ignored when nothing is logging
bool busy();         // printing over USB (started by tapping the brain screen)
int rows_stored();   // rows recorded so far (20 per second)
bool pending();      // a recording is running, or stopped and not printed yet (the Brain screen shows the field map for that)
bool row_pose(int i, double& x, double& y, double& th);   // odom pose of a stored row, false if there is no such row

}  // namespace recorder

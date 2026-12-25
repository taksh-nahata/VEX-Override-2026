# Auton planner (`tools/planner.html`)

Double-click the file. Works offline, no install.

1. Set the start pose (field inches from center, +x right, +y up, heading 0 = up, clockwise).
2. Click a goal (score), a pin (pickup) or the floor (drive point). Set heading, lift heights and speed per step.
3. Fix every orange warning, then **Copy code**.
4. Paste the block into `src/autons.cpp`, add `void planned_auton();` to `include/autons.hpp`, add the `auton_options` line (first line of the output) to `src/main.cpp`. Build, upload.
5. First run at low risk. Fix misses with the `_DEEP` / `_RIGHT` numbers at the top of the block: rebuild, run again.

The plan is saved in the `// PLAN` line of the code. **Load from pasted code** brings it back.

**Checked:** the planner reproduces `tenth_auton`'s five score/pickup points within 0.21 in, and its output compiles. **Not checked:** no planner-made auton has run on the robot.

## It cannot be perfect
The robot has odometry, an IMU, three wall sensors and a down-facing lift sensor. **Nothing on it can see a pin or a goal.** A pin that is 1 in off stays 1 in off unless the intake is wide enough to catch it or a person changes a number.

## Accuracy audit

| What goes wrong | What we know | What handles it | What is left |
|---|---|---|---|
| Field element off by ±1 in | Not sensable | Pickups drive 6 in past the pin on a straight 8 in final leg, so error along the line doesn't matter | Sideways error. Measure the element and set `_RIGHT` |
| Practice field differs from the CAD | 12-21: points snapped to CAD were 3-8 in off on the practice field (note on `eleventh_auton`). Cause never pinned down | `_DEEP` / `_RIGHT` per target | **Biggest risk.** Test on a field before trusting a new route |
| Robot placed wrong at start | Hand placement varies by inches between runs | `align::start()` shifts odom using the wall sensors | No correction if the sensors see nothing or the error is too big. Use the same placement jig every time |
| Heading drift | 1° = 1 in over 57 in. Tuned turns end within ~0.7° | IMU; straight final legs | A hard hit shifts heading for the rest of the run |
| Distance drift | Tracking wheels read within ~1% (0.6 in over 60 in) | Unpowered pods, so wheel slip and drive backlash don't count; `align::fix()` at scores | Pod bouncing off the tile when hit or tipping |
| Stopping short | 0.3-0.7 in with tight exits; 2.4-3.2 in with loose ones | `tight_stops`, `fast_stops`, score/pickup "deeper" values | Raise `_DEEP` if it still happens |
| Body hits a goal before arriving | Caused the 2.2 / 3.3 in short stops on 12-19 | Footprint sweep from the robot CAD warns in the planner | Turn sweeps are not checked, only straight legs |
| Acceleration, wheel slip, tipping with lift high | | EZ slew (60 start, 4 in ramp); lift lowers only over the last inches | Watch high-lift turns |
| Lift kick shoves the drive | Seen in earlier runs | Lift starts before or during cruise (`go_async`) | |
| Low battery | Lower top speed and torque | Drive moves are closed-loop, so distance holds; timing stretches | Swap in a charged battery every match |
| Hot motors | V5 motors cut power at 55 °C | Brain screen shows the hottest drive motor | Let them cool between skills runs |
| Loop timing / CPU | EZ and odom run every 10 ms | Nothing needed | |
| Wall sensor noise | About ±15 mm close, ~5% far; people and robots read as walls | `fix()` rejects jumps over 4 in; constant wall snap stays off (made it worse in simulation) | No fix when away from walls |
| Lift height sensor | Can read the top of a goal instead of the floor | | Check lift height over goals |
| Claw grabs air | | `claw::grab` detects a grip by motor current | The route doesn't retry: it scores nothing and continues |
| Toggle color misread | Venue lighting | Color sensors | Check on the venue field |
| Partner or opponent contact | Not sensable | Every move has a timeout, so it never hangs | Pick a route that avoids your partner's side |
| Time over 15 s | | Planner shows a rough estimate | Trust the controller's `AUTON x s` line |
| Wrong auton or unplugged cable | | | Pre-match check: selector, Brain screen, both pods, IMU |

## Tournament routine
1. Practice field: run each route 5 times. Change a number only when the miss repeats.
2. One change at a time. Commit what worked.
3. Keep the last good auton in the list. Add new ones, don't overwrite.

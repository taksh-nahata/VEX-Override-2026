# Auton planner (`tools/planner.html`)

Double-click the file. Works offline, no install.

1. Pick **Red/Blue** and **Left/Right**.
2. Click a goal (score), a pin (pick up) or the floor (drive). Points snap to the field; hold Alt to stop snapping. Click a step's card to change it.
3. **Preview** plays it. Fix orange warnings.
4. **Save to robot**: choose `2026-ez4/src/planned.cpp` and replace it. Upload, pick **Planned** on the Brain.

Misses at a tournament: change the `_DEEP` / `_RIGHT` numbers at the top of `planned.cpp` and upload again. Saving from the planner overwrites them.

## What it optimizes
- **Whole route:** tries many approach angles and back-out distances at every target together, and keeps the fastest route that hits nothing. A pinned approach, back out or speed is left alone.
- **Speed:** 85-120 by leg length; the last 8 in into a goal (70) or pin (35) stays slow.
- **Motion:** turns under 20 deg are steered out while driving; back-outs flow into the next move unless a wall check needs a stop.
- **Lift:** the tuned `tenth_auton` heights, by how many pieces are already on the goal (carry 9.5 / 14.2 / 23.9, place 4.2 / 5.4 / 15); neutral and center goals are higher by their riser. Change them per step.
- **Skills:** the Match / Skills switch keeps two separate plans. Skills has a 60 s budget and saves to `src/planned_skills.cpp` ("Planned skills" on the Brain).
- **Matchload:** click a loader. It drives to a point in front, squares to the wall (within 1 deg), checks its line on the wall sensors and shuffles back onto it if off, drives straight in, backs out 2 in, waits 0.3 s, backs out. Depths and goal heights are the ones from `skills_auton`.
- **Toggle:** click a wall toggle. It squares up, backs into the wall and flips.
- **Back-outs:** can angle toward the next target, so there is no turn in place after them.
- **Grab:** a pickup move ends as soon as the claw current or speed shows it has the piece. A high load (carry over 12 in) drives no faster than 95.

The time shown is an estimate, not measured.

## What corrects itself on the robot
- **Wall sensors:** at stops where a sensor is square to a wall, under 20 in, with nothing in the way, the odom is corrected (`align::fix`). At a score it then moves to where it should be (`auton::seat`): straight for a short or long miss, back 6 in and in again for a sideways miss over 1.25 in. Most mid-field stops have no view, so nothing happens there. The team's simulation (`tools/sim_walls.py`) says this is neutral when odom drift is 1% and helps at 3% or more.
- **Claw current:** a pickup that grabbed nothing backs off 6 in, re-reads the walls and comes in 2 in deeper once (`auton::regrab`, costs about 1.5 s).
- **Start wall:** if the first turn would hit the wall, it drives out 8 in first.
- **Approach "Auto":** picks the way into each target that hits nothing.

The plan is saved in the `// PLAN` line of `planned.cpp`. **Load from a // PLAN line** brings it back.

**Checked:** the planner reproduces `tenth_auton`'s five score/pickup points within 0.21 in, and its output builds with the robot program. **Not checked:** no planner-made auton has run on the robot.

## It cannot be perfect
The robot has odometry, an IMU, three wall sensors and a down-facing lift sensor. **Nothing on it can see a pin or a goal.** A pin that is 1 in off stays 1 in off unless the intake is wide enough to catch it or a person changes a number.

## Accuracy audit

| What goes wrong | What we know | What handles it | What is left |
|---|---|---|---|
| Field element off by ±1 in | Not sensable | Pickups drive 6 in past the pin on a straight 8 in final leg, so error along the line doesn't matter | Sideways error. Measure the element and set `_RIGHT` |
| Practice field differs from the CAD | 12-21: points snapped to CAD were 3-8 in off on the practice field (note on `eleventh_auton`). Cause never pinned down | `_DEEP` / `_RIGHT` per target | **Biggest risk.** Test on a field before trusting a new route |
| Robot placed wrong at start | Hand placement varies by inches between runs | `align::start()` shifts odom using the back sensor (distance from the wall only) | Sideways is not corrected: the side sensors see cup edges there. Use the same placement jig every time |
| Heading drift | 1° = 1 in over 57 in. Tuned turns end within ~0.7° | IMU; straight final legs | A hard hit shifts heading for the rest of the run |
| Distance drift | Tracking wheels read within ~1% (0.6 in over 60 in) | Unpowered pods, so wheel slip and drive backlash don't count; `align::fix()` at scores | Pod bouncing off the tile when hit or tipping |
| Stopping short | 0.3-0.7 in with tight exits; 2.4-3.2 in with loose ones | `tight_stops`, `fast_stops`, score/pickup "deeper" values | Raise `_DEEP` if it still happens |
| Body hits a goal before arriving | Caused the 2.2 / 3.3 in short stops on 12-19 | Footprint sweep from the robot CAD warns in the planner | Turn sweeps are not checked, only straight legs |
| Acceleration, wheel slip, tipping with lift high | | EZ slew (60 start, `SPEED_UP_IN` ramp in planned routes); lift lowers only over the last inches | Watch high-lift turns |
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

## The screen

- **Map / 3D:** 3D shows the field from its CAD and your robot driving the route (drag to look, scroll to zoom, Follow robot). Add steps on the map.
- **Bottom bar:** one block per step, sized by its time; drag it to move through the run, Space plays.
- **Files:** `field_data.js` (field), `robot_mesh.js` (robot model, optional), `view3d.js` (3D). Keep them next to `planner.html`.

## Curves and tracking

- **Curved moves** (checkbox): a curve is used only when the turn is over 20 degrees, it bends one way only (no S-shapes), and it saves at least `CURVE_COST` (0.5 s) over turn-then-straight. The planner imitates EZ's boomerang to draw and collision-check it; the robot's real curve will differ a little, and it has not run on the robot.
- **Speed:** full speed until `SLOW_IN` inches from where it stops (14 pickup, 10 score), then `END_SPEED`. Those are at the top of `planner.html`. In the saved code, `SPEED_UP_IN` (6) lets a planned route go faster than the 60 the hand-tuned autons run at; set it to 1000 to hold 60. **Not yet run on the robot at these speeds.**
- **Kalman wall tracking** (checkbox, on for skills): `align::track` corrects x and y from the wall sensors for the whole auton. The IMU owns the heading. In simulation it cuts the typical error by 20 to 30 percent.

## The aligner

Every goal has the same 3.22 in radius footprint at the floor. From the field CAD, alliance goals narrow above 0.5 in (2.82 radius at 1 in), neutral and center goals stay wide to about 3 in. A plate about 0.2 in off the floor sees them all the same size.

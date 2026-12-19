# teamblueVEX Override 2026-27 (EZ-Template 4)

Robot code for team 20000Z. PROS 4 + EZ-Template. **Start with the TEST GUIDE below.** You do not need to know how to code.

## TEST GUIDE (first time, about 20 minutes)

### 1. Install (once)
1. Install **VS Code**: https://code.visualstudio.com
2. Install **Git**.
   - Windows: https://git-scm.com/download/win (click Next on everything).
   - Mac: open the Terminal app (press Cmd+Space, type Terminal) and run `git --version`. If it offers to install the developer tools, click Install and wait.
3. In VS Code, open Extensions (the 4 squares on the left, or Cmd+Shift+X on Mac / Ctrl+Shift+X on Windows), search **PROS**, install the one by *Purdue SIGBots*.
4. Click the PROS icon (left bar). The first time, it downloads the toolchain by itself. Wait until it says it is done (a few minutes).
5. Also install **Python 3** from https://www.python.org (Windows: tick "Add python to PATH"). Only needed to turn recordings into code.

**Mac note:** everywhere below, use `python3` instead of `python`. Use **Control+C** (not Cmd) to stop a running terminal command. If VS Code says it can't find `pros` after step 4, quit VS Code completely (Cmd+Q) and reopen it.

### 2. Get the code (once)
Open a terminal in VS Code (Terminal menu, New Terminal) and paste:

```
git clone https://github.com/taksh-nahata/VEX-Override-2026.git teamblueVEX-ez4
```

Then File, Open Folder, pick `teamblueVEX-ez4`. (Mac: it is in your home folder, or wherever your terminal was when you ran the command.) (To get new changes later, open a terminal in that folder and run `git pull`.)

### 3. Put it on the robot
1. Plug the V5 Brain into the computer with the USB cable. Turn the Brain on.
2. In the PROS sidebar click **Build and Upload** (or in the terminal: `pros mu`).
3. Wait for "Upload complete". The robot restarts itself. Unplug the cable.

If the build says "command not found" or the toolchain is missing, restart VS Code and try again.

### 4. Drive it
Controls are in the table at the bottom of this page. The Brain screen shows the robot status.

### 5. Test the map (see where the robot thinks it is)
This shows the field on the Brain screen with the robot moving on it.
1. Put the robot at the auton start spot. On the controller press LEFT or RIGHT until the screen shows the auton you want (for a test use **Second auton**).
2. Press **R1 and R2 together**. The controller buzzes once, long, and the Brain screen switches to the field map.
   Then step back and keep the robot still for 4 seconds: 3 seconds in, the wall sensors read the start by themselves (double buzz). Don't push before then. Press **DOWN** at every stop where it scores (hold still about 2 s, wait for the buzz): the converter turns that stop into a drop even with no claw on the robot, and the reading it takes measures how far the odom has drifted there. The sensors only read at those moments, so people next to the robot aren't measured.
3. Push or drive the robot around. The robot outline and its trail move on the map. Stop for about 1 second at every pin pickup and every goal.
4. Press **R1 and R2 together** again. The controller buzzes twice, short. The map stays up, waiting to be printed.
5. Look at the map: is the robot where it really is on the field? Note what is wrong (off by how many inches, wrong direction).

### 6. Save a recording to the computer (so it can become auton code)
1. Plug the controller into the computer with USB (the Brain can stay off the cable).
2. In a terminal in the project folder run:
   ```
   pros terminal --output rec.csv
   ```
3. Do step 5 (press R1 + R2, move the robot, press R1 + R2).
4. **Tap the Brain screen.** The recording prints to the terminal (takes a few seconds). Wait for it to stop, then press Ctrl+C to close.
5. Turn it into code:
   ```
   python tools/path_to_auton.py rec.csv my_auton --start 62.3 6.0 270
   ```
   (Mac: `python3 tools/path_to_auton.py ...`)
   (`--start X Y direction` is where the robot started on the field, in inches from the field center. `270` is facing left.) It prints code lines. Send them to Taksh in the software chat, do not paste them into the project yourself.
6. Holding LEFT while you press R1 + R2 prints the last recording again if you missed it.

### 7. Test an auton at home
1. Put the robot on its start spot, pick the auton with LEFT / RIGHT.
2. Press **DOWN** (it only works when not plugged into a field).
3. The controller shows "AUTON x.x s ok". A match stops at 15 s, so "TOO LONG" means it needs trimming.
4. Measure how far off the robot ended from where it should be and tell Taksh the number in inches.

## What to report back
Post in the software channel: what you tested, the auton name, what you expected, what happened (inches or degrees off), and the `rec.csv` file if you made one.

## Controls
| Button | What it does |
|---|---|
| Sticks | Drive |
| R1 / R2 | Lift up / down (R2 is 60% speed) |
| L1 | Open / close the claw |
| L2 | Spin both toggle motors to red |
| UP (hold) | Spin the right toggle by hand |
| A / B / X | Lift to cup+pin / pin / extract pin heights (claw closes) |
| Y | Lift to 6.5 in (claw closes) |
| LEFT / RIGHT | Pick the auton |
| DOWN | Run the picked auton (not at comps). While recording: read the wall sensors (stand clear, robot still) |
| R1 + R2 together | Start / stop recording the path (and show the map) |
| LEFT + R1 + R2 | Print the last recording again |
| LEFT + RIGHT together | Lift limits off / on |

## Files
- `src/main.cpp` chassis, driver control, auton selector
- `src/autons.cpp` autons
- `src/subsystems/` lift, claw, toggles, recorder, livemap (Brain map)
- `include/globals.hpp` all the ports
- `tools/path_to_auton.py` recording to auton code
- `TODO.md` what is still left to tune

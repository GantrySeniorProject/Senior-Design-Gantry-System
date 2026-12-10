# Breadboard Gantry: How the Tests Work

Companion to `TEST_CASES.md`, which lists what is tested. This file explains how each test does it.

## How to run them

| Suite | Command (Windows) | Passes when |
|---|---|---|
| Motion | `gcc -Wall -Wextra -Werror -std=c11 -I main test/test_motion.c -o test_motion -lm && ./test_motion` (from `blink`) | prints `ALL TESTS PASSED (0 failures)` |
| Keypad | same with `test_keypad.c` | same |
| Rail | same with `test_rail.c` | same |
| Web page | `msedge --headless=new --dump-dom file:///.../web-control/test.html` or open it in a browser | shows `ALL TESTS PASSED (N checks, 0 failures)` |
| Real board | `python board_test.py COM8` (ESP-IDF Python, monitor and page closed) | every line says `PASS` |
| Board parser only | `python board_test.py --selftest` | prints `selftest OK` |

The C tests compile with all warnings turned into errors. Every check goes through a `CHECK(condition, message)` macro. A failing check prints its line number and message and adds 1 to the failure count, and the program exits with code 1 if any check failed.

## Main idea: test the real code against a fake machine

The firmware logic lives in `motion.h`, `keypad.h` and `rail.h`. Those headers never touch the ESP32 hardware directly. They call functions that are passed in: a "step this motor" function and a "read pin" function. On the board these are the real GPIO drivers. In the tests, fake versions record what happened and play the part of the hardware. **The tests run the exact same C code that is flashed on the board.**

## 1. Motion controller (`test_motion.c`)

### The simulated machine
- **Rails:** the machine has two axes, X and Y. Each has a carriage position in steps. The MIN switches are at step 0. The MAX switches are at X = 2900 and Y = 2100 steps.
- **Starting position:** the carriage starts at X = 1000, Y = 700, so homing has to search in both directions.
- **Limit switches:** a limit reads "pressed" whenever the carriage is at or past its position. A test can also force a switch pressed (`forceMin` / `forceMax`) or hold the E-stop (`estop`).
- **Motors:** each call to the step function moves the fake carriage 1 step. The simulator counts:
  - steps per axis;
  - steps in the current tick;
  - whether any step happened while faulted. That's a bug flag that must stay false.
- **Time:** one `sim_tick` reads the fake switches and calls `motion_tick` with a 1 ms time step, like the board's 1 kHz timer. `run_while(mode, limit)` ticks until the controller leaves a mode, or gives up at a tick limit so a bug can't hang the test.

### Two passes
The whole suite runs twice:
1. at the original settings: VMAX 600, AMAX 1200, HOME_SPEED 300;
2. at the current `main.c` settings: VMAX 700, AMAX 1800, HOME_SPEED 600.

The failure count is printed for each pass.

### S-curve profile
- The profile is planned for 10 distances from 0 to 12,288 steps.
- Position is sampled every 1 ms until the move ends.
- **Never reverses:** each sample is at or past the one before (allowing 0.001 rounding).
- **Step rate:** the rounded step count goes up by at most 1 per sample.
- **Speed:** the change between samples never goes over VMAX (+1%).
- **Acceleration:** measured as a second difference over 10 ms windows, so float rounding doesn't show up as noise. It must stay under AMAX (+5%). Moves of 1450 steps or more must reach at least 95% of AMAX, and moves of 4096 or more must reach 99% of VMAX.
- **End point:** the position at the end time equals the distance exactly, and still does 5 s later.

### Homing
- **Home all:**
  - Run `h` and record which axis is homing on every tick. The order must be X, then Y.
  - After every tick, the axis not being homed must not have moved.
  - At the end, each span must equal the switch distance (2900 / 2100), with at most 1 step per tick during homing.
  - Then the return move runs. X and Y must both end at step 0.
- **Moves refused:** `motion_start_move` is called before homing and during homing, and must return "not homed" or "busy".
- **homeReturn off:** a second run turns off the return to 0,0. The axes must stay on their MAX switches.
- **One axis:** home only Y. Y must be homed and back at 0, and X must not have moved one step. An X move is then refused (X not homed) and a Y-only move works. Bad axis numbers (7) and bad counts (0, 3) must be rejected.

### Straight-line moves (`check_line_move`)
- Before the move, record the start, the target, and the axis with the longest distance (the lead axis).
- Every tick, compute how far along the lead axis is (0..1). Each other axis must be within **1.5 steps** of the same fraction of its own distance, so the carriage stays on the straight line.
- Every tick, each axis must stay between its start and its target, so it never overshoots or backs up.
- At the end:
  - the mode is IDLE;
  - each motor is exactly on its target, and the controller's count matches;
  - no axis made more than 1 step in any tick.
- **Moves used:**
  - a diagonal;
  - a shallow line;
  - a steep line;
  - a zero-length move;
  - an X-only and a Y-only move;
  - full-rail moves;
  - coordinate 2048, which must land exactly mid-rail (Y step 1050).
- **Timing:**
  - count the ticks for a 1450-step X move, which must match the planned profile time to within 3 ms;
  - in the faster pass, it must also be at least 200 ms quicker than at the original settings.
- **Stop:** start a move, tick 800 times, call stop, tick 200 more. The carriage must not have moved after the stop and must be somewhere mid-rail.

### Limits
- **Limit hit mid-move:**
  - Move toward MAX, tick 1000 times, then force Y MAX pressed.
  - Y must not take another step, and the fault must be `LIMIT` on axis Y.
  - Both axes lose homing.
  - Release the switch and tick 500 more. No motor may move.
  - `r k`, moves and homing are all refused. Plain `r` clears the fault, and moves then require homing again.
- **Wrong side doesn't stop it:** at 0,0 both MIN switches are pressed. A move away from them must still complete normally.
- **Non-moving axis:** X MAX is forced pressed during a Y-only move, and the move must still complete.

### Skip detection
The controller's virtual encoder is told to drop steps (`skipInject`). Commanded steps that never reach the motor are what a skipped step looks like.
- **8 skips on a Y move:** must fault `SKIP Y`, at exactly the threshold + 1 error (5 steps). A reset must not re-fault straight away.
- **4 skips on an X move (equal to the threshold):** must not fault. The fake motor must really end 4 steps short of where the controller thinks it is.

### E-stop and keep homing
- **E-stop mid-move:**
  - Tick 700 times into a move, then hold the E-stop for one tick. It must fault `ESTOP`.
  - 300 more ticks must move nothing.
  - Keep homing must be offered. After `r k`, every axis is homed at the exact position where it stopped, and the move can then be finished in a straight line.
- **Pushed carriage:** after an E-stop, add 10 to Y's encoder, as if someone pushed the carriage. `r k` must be refused, and plain `r` must unhome Y and resync its count.
- **E-stop during homing:**
  - after 200 ticks of the first axis: no keep, because nothing is homed yet;
  - while homing Y after X is done: keep restores X only, Y stays unhomed, X moves work, and Y moves are refused.
- **Held E-stop:** reset with the E-stop still held. The next tick must fault again.

### Paths (`w`)
- **The path:** an L-shaped 4-waypoint path along grid lines: (2048,0) → (2048,2048) → (4096,2048) → (4096,4096).
- **Every tick:**
  - on an X-only segment Y must not change, and on a Y-only segment X must not change;
  - each motor moves at most 1 step;
  - the carriage must pass through every corner.
- **At the end:** the path queue is empty and the carriage is exactly at the last waypoint.
- **Refused paths:**
  - a second path while one runs;
  - an empty path;
  - 65 points;
  - a coordinate of 4097 or −1.

  After these the controller must still be idle.
- **Long path:** a 64-point zigzag must finish exactly on its last point.
- **Stop and E-stop:**
  - Tick 1500 times into a path, then stop, or hit the E-stop and do `r k`.
  - 3000 more ticks must move nothing, so the rest of the path is dropped and never resumes.
  - Paths are refused when not homed.

### Homing errors and no timeout
- **RAIL SHORT:** put the X MAX switch 30 steps past MIN. Homing must fault `RAIL SHORT` on X.
- **HOME TIMEOUT:** with a step limit of 3×4096 and the X MIN switch 99,999 steps away, homing must fault `HOME TIMEOUT` on X. Y must not have moved, because X homes first.
- **Starting on the switches:** start every axis on its MIN switch. Homing must still work.
- **No limit (step limit 0):**
  - A run with X 15,000 steps from its MIN switch (past the old limit) must home with no fault and end at 0,0.
  - With no switches at all, after 200,000 ticks (200 s) it must still be homing with no fault.
  - `x` must then end it with the axis unhomed, and an E-stop must fault it with no steps afterwards.

### Motor direction
- For all 8 half-step phases, check the next phase going forward and backward, normal and reversed.
- A reversed +1 must equal a normal −1, and reversed forward then back must return to the start phase.

## 2. Keypad (`test_keypad.c`)

Only the E-stop is read from the keypad. Keypad pin 5 (row R4) goes to GND and pin 4 (column C1) to GPIO 4; nothing else is wired.

### The fake keypad
- The 4×4 keypad is modeled as a switch network. Holding a key connects its row wire to its column wire.
- **Wiring as on the board:** R4 is tied to GND, C1 has a pull-up, and every other wire is unconnected.
- **Reading C1:** the test joins all wires connected through held keys and checks whether C1's group reaches GND. That decides whether the pin reads low.
- **Pin rules:** the fake hardware fails the test if the code reads any pin other than C1, or reads more than once per check.

### What is run
1. **All 65,536 combinations (every possible set of held keys):**
   - the result must always match the switch network;
   - whenever `*` is held, the E-stop must be reported;
   - without `*`, an E-stop may only come from a "sneak path" through 3 or more held keys (for example 0 + 2 + 1 joins C1 to GND through R1 and C2). 1 or 2 keys can never cause one. A sneak path reads as an E-stop, which errs on the safe side. The test prints how many combinations do this (21,433).
2. **Each of the 16 keys alone:** only `*` gives the E-stop.
3. **Named combinations with known answers:**
   - nothing held, and `*` alone;
   - `0#D` (the rest of row 4) and `147` (the rest of column 1) do nothing;
   - the old MAX keys `1A` do nothing;
   - `01` does nothing, and `012` is a sneak path that reads as an E-stop;
   - every key held at once still gives the E-stop.

## 3. Rail coordinates and homing decisions (`test_rail.c`)

- **Coordinate mapping**, for 7 rail lengths (64 to 12,288 steps):
  - Convert every coordinate 0..4096 to steps. The results must never go down, must stay on the rail, and 0 / 4096 must land exactly on the ends.
  - Converting back must land within half a step's worth of coordinate.
  - Converting every step to a coordinate and back must be exact on short rails, and within half a coordinate on long ones.
- **Edge cases:**
  - out-of-range inputs are clamped;
  - a rail length of 0 (not homed) gives 0 instead of dividing by zero;
  - coordinate 2048 on a 2900-step rail must be step 1450.
- **Homing decisions:** the homing decision function (`home_check`) is called directly with chosen inputs:
  - seeking MIN, nothing pressed, keeps going;
  - MIN pressed is found;
  - MAX is ignored while seeking MIN;
  - MIN is ignored while seeking MAX, because it is still pressed as the carriage leaves it;
  - MAX found at exactly the minimum span (64 steps) is OK, and 1 step less is `RAIL SHORT`;
  - one step over the limit times out;
  - a pressed switch beats a timeout;
  - with a limit of 0 or −1, even 2 billion steps never time out.
- **Keep-homing decisions:** called with each combination of:
  - E-stop or another fault;
  - homed or not;
  - encoder drift of ±4 (allowed) or ±5 (too much);
  - commanded-vs-encoder error of ±5.

  The first problem found must be the one reported.
- **Full homing runs:** a copy of the controller's homing loop (1 ms ticks, the same acceleration and speed, a 200,000-tick cap) is run with chosen start and switch positions:
  - a typical mid-rail start;
  - starting on the MIN switch;
  - starting on the MAX switch;
  - switches at negative positions;
  - a 30-step rail (must be `RAIL SHORT`);
  - a MIN or MAX switch that is too far away (must time out with the 3×4096 limit).

  When it succeeds, the measured span and the stopping point must equal the switch positions exactly.
- **No limit:** with the limit off, switches 13,000–30,000 steps away must home with the exact span. No switch at all must still be running after 200 s, and a short rail is still caught.

## 4. Web page (`test.html`, 13,436 checks)

`test.html` loads the page's real logic file, `gantry.js`, and calls its functions directly. Random tests use a fixed seed (12345), so any failure can be reproduced exactly.

- **Status line parsing:**
  - A full `@S` line must turn into exactly the expected object.
  - Every field holds 2 values, X and Y.
  - Also tested: a negative step count, `keep=1`, a line preceded by echoed typing, a trailing carriage return, a fault name with spaces, `path` values, an unknown axis name (Z) and unknown extra fields (the old `zon=`), which are ignored.
  - Lines with 1 value or the old 3 values, a garbled number, a missing field or the old one-axis format must be rejected (return null).
  - The page's logic must only know axes X and Y, with no Z helpers left.
- **Grid cells**, for each size (3, 8, 16, 32):
  - every cell centre is a whole number within half a coordinate of the true centre;
  - the centre falls in its own cell, and both edges of every cell map back to that cell;
  - 3×3 centres must be 683, 2048 and 3413.
- **Blocked cells:**
  - Block one fine cell and check it shows in the right 16×16 and 8×8 cells.
  - Block an 8×8 cell: 16 fine cells get blocked.
  - Unblock a quarter of it: the cell must stay blocked, then unblocking all of it clears it.
  - Saving and loading must give the same result, and junk in the saved text must be ignored.
- **3×3 grid:**
  - Block each of the 9 cells in turn. Compare all 1,024 fine cells against "which 3×3 cell holds this fine cell's centre". Only that 3×3 cell may show as blocked, and unblocking must clear everything.
  - The 9 cells together must cover all 1,024 fine cells exactly once.
  - Boundary fine cells (columns 10, 11 and 21) must land in the right column.
- **A\* against a brute-force reference:**
  - 250 random grids: 200 of size 8×8 and 50 of size 16×16, with 0–45% blocked.
  - The reference is a simple search that checks every possible state. It's slow, but easy to verify by eye.
  - A\*'s path must:
    - start and end in the right cells;
    - move one cell up, down, left or right at a time;
    - never enter a blocked cell;
    - report its length and turn count correctly.
  - The length and turn count must equal the reference's for every 8×8 grid and every 10th 16×16 grid.
  - When the goal can't be reached, A\* must return nothing. Both solved and unreachable cases must occur.
  - Also tested:
    - leaving a blocked start cell;
    - a start off the grid;
    - a straight trip on an open 32×32 grid that must expand fewer than 200 states, which shows the heuristic guides the search;
    - an open diagonal trip that must be one L-turn, not a staircase.
- **Plans sent to the board** (`checkPlan`, for every plan):
  - the number of waypoints is 1–64;
  - the last waypoint is the goal cell's centre;
  - every waypoint is a whole number from 0 to 4096;
  - every move changes only X or only Y;
  - every cell a move crosses is free (the start cell is allowed).

  The test cases:
  - an open grid;
  - a wall with one gap, at 8×8, 16×16 and 32×32;
  - a blocked goal, a sealed wall, "already there", not homed, a bad size and too many moves, which must each give the right error;
  - 120 random plans spread over all 4 sizes.
- **A\* step log:**
  - Over 60 random grids, recording the steps must not change the result.
  - The log must start with the setup and end at the goal (or report "no path").
  - It must have one "expand" line per state A\* looked at.
  - f must never go down from one step to the next.
  - Every h must equal the Manhattan distance, and every f must equal g + h.
  - Every "skipped: blocked" entry must really be blocked.
  - The panel text must contain the header, the explanation of h and f, the goal line and the exact `w` command. Very long searches must be shortened while keeping the result.
- **Buttons:** a table of 36 rows of (button, machine state, expected command). For example, HOME while moving must send nothing, keep-reset with the E-stop still held must send nothing, and the old Z buttons (`home:Z`, `z:...`) send nothing. Path planning is only allowed when idle with both X and Y homed.
- **Hints:** each machine state must show the right help text. Hints must never mention Z or keypad limit keys.
- **E-stop sound:**
  - Each pair of status lines (before → after) is checked for "start the sound" and "stop the sound".
  - A 12-line session with 2 E-stops must play exactly twice and stop exactly twice.
  - Connecting to a board that is already stopped must not play.
- **YouTube and audio:**
  - 13 link formats must give the right video ID and start time.
  - 8 bad links must be rejected, including look-alike domains such as `youtube.com.evil.com`.
  - Error codes must give the right messages.
  - Audio files must be accepted, and images or text files refused.
- **Other:**
  - the serial line splitter handles partial lines, CRLF and empty lines;
  - the USB filter accepts the CH340 chip and rejects other devices.

## 5. Real board (`board_test.py`)

- **Setup:**
  - Opens the serial port at 115200 with the reset lines held off, so the ESP32 doesn't reboot.
  - Turns on the status stream and reads every `@S` line in the background.
- **Commands:** typed exactly as the web page sends them. The simulated limit commands (`px0`, `px1`, `py0`, `py1`) stand in for the limit switches; the keypad only has the E-stop.
- **Checks:** each check waits up to a few seconds for the status to reach the expected state, then prints `PASS` or `FAIL` together with the current status.
- **Steps in order:**
  1. Status rate: 30–50 lines in 2 s. Startup state: idle, nothing homed.
  2. `e` → ESTOP, `h` refused, `r` clears it.
  3. Home each axis: the step count must fall toward MIN, restart near 0 after `p0`, rise toward MAX, and `p1` sets homed with a measured span. Homing must end at 0,0.
  4. `g 0 0` and `g 2048 2048`: the step counts must be 0,0 and then within 1 step of mid-rail. The old Z commands (`z 0`, `h z`) must do nothing.
  5. A 3-move path: the status must show 1/3, 2/3 and 3/3. Then `x` mid-path and bad paths: nothing may move afterwards.
  6. A 64-waypoint path must finish at the right place, and a 65-waypoint path is refused.
  7. E-stop while idle and while moving, then `r k`: homing and position must be kept, and moves work afterwards.
  8. `px1` mid-move → `LIMIT X`, everything unhomed, `r k` refused, `r` works, moves need homing.
  9. `h y` homes only Y and ends at 0, then X is homed too. 8 simulated skips on Y plus a Y move → `SKIP Y`. An E-stop during homing gives no keep, and `q0` stops the stream.
- **Status:** the full run has **not been done on the board yet**. Only the parser self-test has been run: a sample status line must be parsed correctly, and bad lines must be rejected.

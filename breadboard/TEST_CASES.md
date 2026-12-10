# Breadboard Gantry: Test Cases

## Firmware logic on the PC (`blink/test/`, gcc)

### `test_motion.c`: motion controller (X and Y)
Runs twice: at the original settings (600 / 1200 / 300) and at the current ones (VMAX 700, AMAX 1800, HOME_SPEED 600).

**S-curve profile**
- Ends exactly on the target distance and stays there
- Never reverses
- At most 1 step per tick
- Never goes over VMAX or AMAX
- Long moves reach full VMAX and AMAX
- Negative distance is handled

**Names**
- Axis, mode and fault names are correct

**Home all**
- Homing order is X, then Y
- Only the axis being homed moves
- Each span is measured correctly
- Ends at 0,0
- Moves are refused before homing and while homing
- With homeReturn off, the axes stay at MAX

**Home one axis**
- Only that axis gets homed and the other doesn't move
- Bad axis numbers and bad counts are rejected

**Straight-line moves**
- X/Y moves stay within 1.5 steps of a straight line
- Each move ends exactly on its target and never overshoots
- A zero-length move, an X-only move and a Y-only move work
- Coordinates map to the right steps
- Move time matches the S-curve and is faster than the original settings
- `x` stops a move mid-way

**Limits**
- Hitting a limit mid-move faults `LIMIT <axis>`
- Every axis loses its homing on a limit fault
- Nothing moves while faulted
- `r k` is refused after a limit fault
- A limit only matters when its axis moves toward it (X MAX held during a Y-only move is ignored)

**Skip detection**
- Skips equal to the threshold don't fault
- One skip past the threshold faults `SKIP Y`
- `r k` is refused after a skip fault
- No instant re-fault after a reset

**E-stop and keep homing (`r k`)**
- E-stop latches and the motors stop dead
- Keep homing is offered only for axes that were homed
- `r k` is refused if an encoder moved
- An E-stop during the first homing offers no keep
- A held E-stop re-latches

**Paths (`w`)**
- Each segment moves only X or only Y as planned
- The path passes through every corner and ends at the last waypoint
- A 64-waypoint path works
- Empty, too-long and out-of-range paths are refused
- A new path is refused while one runs
- `x` and E-stop drop the rest of the path
- Nothing resumes after a reset
- A path needs X and Y homed

**Homing errors**
- `RAIL SHORT` when MAX is too close to MIN
- `HOME TIMEOUT` when a step limit is set
- Starting on the MIN switch works

**No homing timeout**
- Far-away switches still home fine
- With no switch at all, homing keeps going without a fault
- `x` and E-stop both stop it

**Motor direction**
- Reversed half-step phases go the opposite way
- A reversed step forward and back returns to the same phase

### `test_keypad.c`: keypad E-stop (only `*` is used)
- All 65,536 key combinations: `*` always gives the E-stop
- No single key or pair of keys other than `*` can give it
- Sneak paths through 3+ keys read as an E-stop (safe side)
- Each key alone: only `*` does anything
- Only the E-stop pin is ever read

### `test_rail.c`: rail coordinates and homing decisions
- Coordinate-to-step mapping for many rail spans: 0 and 4096 hit the ends, monotonic, round trips
- Clamping, and no divide-by-zero when not homed
- Homing decisions: find MIN, find MAX, rail too short, timeout
- Ignores the other switch while it's still pressed
- No timeout when the step limit is 0
- Keep-homing check: E-stop vs. other faults, not homed, encoder moved
- Full homing runs: mid-rail start, starting on MIN or MAX, offset switches, short rail, missing switch
- Far-away switches with no step limit

## Web page (`web-control/test.html`, 13,436 checks)
- Status line parsing (X,Y pairs), including fault names with spaces and echoed text
- Old 3-axis status lines are rejected; no Z left in the page logic
- Grid cell centres and edges for 3×3, 8×8, 16×16 and 32×32
- Blocked cells carry over between grid sizes, and save/load works
- 3×3 cells each own exactly their share of the 32×32 grid
- A* matches a brute-force reference on random grids: shortest path, then fewest turns
- A* finds no path when the goal is walled off
- Path corners, and the plan only moves along X or Y
- The plan avoids blocked cells and ends at the goal centre
- Path command text (`w ...`) and the 64-move limit
- A* step log, and that recording it doesn't change the result
- Each button sends the right command in each machine state; old Z buttons send nothing
- Help/hint text in each state, with no Z or keypad limit keys
- E-stop sound triggers only on a new ESTOP and not on connect
- YouTube links and audio files are accepted or rejected correctly
- Serial line buffer splitting
- USB chip filter for finding the board

## Real board (`web-control/board_test.py`)
`--selftest` (parser only) passes. **The full run hasn't been done on the board yet.**

- Status stream rate (~20 Hz) and its startup state
- E-stop latches, homing is refused while faulted, and `r` resets
- Homing each axis with simulated limit presses, ending at 0,0
- Grid moves to 0,0 and the middle of both rails
- Old Z commands (`z`, `h z`) do nothing
- A 3-move path, `x` stopping a path, bad paths refused
- A 64-waypoint path works and a 65-waypoint path is refused
- E-stop then `r k` keeps homing, both when idle and mid-move
- Limit hit mid-move: `LIMIT X`, everything unhomed
- Single-axis homing (`h y`)
- Simulated skipped steps on Y fault `SKIP Y`
- E-stop during homing offers no keep
- `q0` stops the status stream

# cube-solver
Software component for a robotic Rubik's Cube solver

## Layout

```
app/       cube_solver executable: protocol executor driven by the Python program
hal/       hardware abstraction layer: stepper motors (libgpiod) and a dry-run backend
  tools/              `cube_motor U F2 R-` bench-test CLI for turning faces directly
python/    cube_robot: Python API (`cube_robot.api`) for the executor, with tests
solver/    twophase library: C++ port of Kociemba's two-phase algorithm
  include/twophase/   public headers (twophase.hpp includes everything)
  src/                implementation
  tools/              `twophase` CLI
  tests/              unit and solver tests
```

## Building

```sh
cmake -S . -B build            # Release by default; -DCMAKE_BUILD_TYPE=Debug enables ASan
cmake --build build
ctest --test-dir build         # generates the tables into build/twophase on first run
```

The motor backend needs libgpiod >= 2 (found with pkg-config; `-DHAL_GPIO=ON` makes it
required). Without it the build works, but `cube_solver` only runs in `--dry-run` mode.

Inside the Nix dev shell (`nix develop` / direnv) the compiler is the aarch64 cross compiler
for the BeagleY-AI, so the binaries are built for the board and the tests can't run on the host.

## Solver

The solver needs about 70 MB of lookup tables. They are loaded from `./twophase` (or the
directory in `$TWOPHASE_TABLE_DIR`, or `--tables DIR`). Any file that is missing is
generated and saved on startup. This takes about 1 s on a 22-core desktop and about 6 s
on a single core. `$TWOPHASE_THREADS` limits how many threads generation uses.

Cube strings are 54 facelets in the order U1..U9 F1..F9 D1..D9 B1..B9 L1..L9 R1..R9. Each
letter names the face whose center has that sticker's color. Each face is read row by row,
top-left to bottom-right, on this net. B hangs below D, so it is upside down: B1 is the corner
next to D and L. This is the same layout as the color bitmaps below, so square *n* of the
*f*-th face is always at index 9(*f*−1) + *n* − 1.

```
             U1 U2 U3
             U4 U5 U6
             U7 U8 U9
  L1 L2 L3   F1 F2 F3   R1 R2 R3
  L4 L5 L6   F4 F5 F6   R4 R5 R6
  L7 L8 L9   F7 F8 F9   R7 R8 R9
             D1 D2 D3
             D4 D5 D6
             D7 D8 D9
             B1 B2 B3
             B4 B5 B6
             B7 B8 B9
```

The solved cube is `UUUUUUUUUFFFFFFFFFDDDDDDDDDBBBBBBBBBLLLLLLLLLRRRRRRRRR`.

This is not Kociemba's original string layout (faces U R F D L B, B read from behind), so
strings from other two-phase tools need their face blocks reordered and B's nine letters
reversed. Internally the solver still uses Kociemba's layout, because the lookup tables depend
on it. `FaceCube::from_string`/`to_string` convert, and nothing outside them does.

```sh
build/solver/twophase DUUBULDBFBRDFFFBLURDBFDFDRFLDUDBLBRRRULBLUFDURBFRRULLL
# L3 U1 B1 R2 F3 L1 F3 U2 L1 U3 B3 U2 B1 L2 F1 U2 R2 L2 B2 (19f)
build/solver/twophase <cube> [max_length=20] [timeout_s=3]
build/solver/twophase --to <goal> <cube>           # maneuver from cube to goal
build/solver/twophase --random 100 --timeout 0.1   # performance test
build/solver/twophase --generate                   # only build the tables
```

From C++:

```cpp
#include "twophase/twophase.hpp"

twophase::init("twophase");                         // load or generate tables
std::string sol = twophase::solve(cube, 20, 3.0);   // "R2 U1 F3 (3f)" or "Error: ..."
std::vector<int> moves = twophase::parse_moves(sol);
```

`twophase::Solver` gives you an instance-based API that doesn't use the global tables.

## Robot executor and Python client

The Python program (camera and color detection) starts `cube_solver` as a child process and
sends it commands. `cube_solver` runs the solver and the motors, and never acts on its own.

### Protocol

- One ASCII line per message, at most 256 characters, terminated by `\n`.
- Strict request/response: exactly one reply per command.
- `stdout` carries only protocol replies. All logging goes to `stderr`.

| Command | What C++ does | Reply |
| --- | --- | --- |
| *(startup)* | Loads the solver tables and sets up the motors | `READY` (the only unprompted line) |
| `PING` | Nothing | `OK` |
| `MOVE <m1> [<m2> ...]` | Checks all moves, then runs them | `OK` once the motors have stopped |
| `SOLVE <state>` | Solves the state (color bitmaps, see below), then runs the solution | `OK <moves>`, or plain `OK` if already solved |
| `QUIT` | Parks the motors | `OK`, then exits with status 0 |

Moves use Singmaster notation: `U D L R F B`, optionally followed by `'` (counterclockwise) or
`2` (half turn). The robot can only turn faces, so whole-cube rotations (`x y z`) are rejected.
A counterclockwise move is one reverse quarter turn. Because scanning turns faces, Python must
work out the cube's final state from its scan moves before sending `SOLVE`. `SOLVE` accepts the
first solution of ≤ 20 moves, or the best one found within 3 s (`--max-length`,
`--solve-timeout`).

### Cube state: color bitmaps

The Python side sends the state as 36 bytes, written as 72 hex digits: `SOLVE 0011...ff`.

- **Byte order:** 6 colors × 6 faces. Color 1's six bytes come first, then color 2's, and so on.
- **Face order:** within each color, the bytes are for faces 1–6 = U F D B L R.
- **Colors:** color *k* is the color of face *k*'s center.
- **Bits:** each byte is a bitmap of the face's 8 non-center squares. Bit 7 (MSB) is square 1,
  then squares 2, 3, 4, 6, 7, 8, and bit 0 is square 9. The centers are fixed, so they aren't
  sent.
- **Square numbering:** squares are numbered 1–9 left to right, top to bottom, as each face
  appears in this net (the same net as the 54-letter string). B hangs below D, so it is upside
  down compared with the other faces.

```
        U            1 2 3
     L  F  R         4 5 6
        D            7 8 9
        B
```

For example, a solved cube is
`ff0000000000 00ff00000000 0000ff000000 000000ff0000 00000000ff00 0000000000ff`
(spaces added for reading). `python/cube_robot/bitmaps.py` builds the bytes:
`from_faces(faces)` takes 6 faces (U F D B L R), each 9 color numbers 1–6 in reading order.
`encode(state)` converts a 54-letter state, and `api.solve()` sends them as hex. The C++
decoder is `app/src/bitmap_state.cpp`.

For typing by hand, `SOLVE` also accepts the 54-letter cube string described under Solver,
which uses the same layout.

### Errors

Failures reply `ERR <CODE> <message>`. After any error except `MOTOR_FAULT`, nothing has
changed and the executor is ready for the next command.

| Code | When |
| --- | --- |
| `BAD_COMMAND` | Unknown command word |
| `BAD_ARGS` | Missing or extra arguments |
| `BAD_MOVE` | Unknown move, or one the robot can't perform |
| `BAD_STATE` | Not 72 hex digits or 54 letters, a square with no color or several colors, or not 9 of each color |
| `UNSOLVABLE` | Centers don't match their faces, or the state isn't a reachable cube position |
| `MOTOR_FAULT` | A motor failed mid-move. The cube position is unknown, so abort the run. |

Python-side default timeouts: 30 s startup, 2 s `PING`, 10 s plus 1 s per move for
`MOVE`, and 120 s `SOLVE`. On a timeout, Python kills the executor and raises an exception.
If the executor exits unexpectedly, Python raises an exception that includes the exit code.

If Python dies mid-move, the executor notices the broken reply pipe, stops stepping, parks the
motors and exits with status 1. `SIGINT`, `SIGTERM` and `SIGHUP` do the same. EOF on stdin
while idle parks the motors and exits with status 0, like `QUIT`.

`--dry-run` replaces the motors with log lines. Use `--move-delay MS` to simulate motion time
and `--fault-after N` to trigger `MOTOR_FAULT` on the N-th turn.

`--substitute "R'=R' R' R"` makes the motors run other turns in place of one, as a workaround for
a motor that struggles with a move. It applies to `MOVE` and `SOLVE`, replies still list the
requested moves, and it can be given several times (one per move). The replacement must have
the same effect on the cube, or the executor refuses to start. From Python:
`api.start(args=["--substitute", "R'=R' R' R"])`.

### Trying it

Try it by hand without motors:

```sh
build/solver/twophase --tables build/app/twophase --generate   # once: tables next to the executable
build/app/cube_solver --dry-run
```

### Python API

Callers use `cube_robot.api`. Starting the executor and the stdin/stdout protocol are internal
(`cube_robot/_executor.py`).

```python
from cube_robot import api, RobotError, MotorFaultError
from cube_robot.api import Side, Direction

api.start(dry_run=True)                          # launch cube_solver, wait for READY

api.submit_face("U", u_colors)                   # what the camera sees on U right now
api.rotate("R", Direction.CCW)                   # turn sides to bring others into view
api.submit_face("F", f_colors)                   # ...keep submitting until all 54 stickers are seen
moves = api.solve()                              # solve and run it, e.g. ["R", "U'", "F2", ...]

api.rotate(Side.U)                               # U  (clockwise looking at the side)
api.rotate("F", "half")                          # F2
api.rotate_many([("L", "cw"), ("D", "ccw")])     # L D' as one MOVE command
api.stop()                                       # QUIT: park motors, wait for exit
```

- `submit_face(side, colors)` takes the 9 colors the camera sees on that side *now*, in reading
  order on the bitmap net above (B upside down). Each color is a side letter or `Side` (the
  side whose center has that color) or a number 1–6 for the centers of U F D B L R. The center
  must match the side.
- The API remembers every turn made after a face was submitted and moves those stickers along,
  so faces can be captured at any point during scanning. `solve()` raises `ValueError` if
  any sticker hasn't been seen yet. A turn can carry unseen stickers onto a side you already
  submitted, so the scan plan must still cover all 54 stickers. Submitting a side again
  replaces what was seen before.
- `rotate` and `solve` block until the motors stop. A `MOTOR_FAULT` makes the API forget the
  submitted faces (the cube's position is unknown), and `reset_faces()` does so on request.

Python tests (fake executor + end-to-end against `--dry-run`) run as part of `ctest`, or with
`cd python && python3 -m unittest discover -s tests`.

## Sampling cube colors and training the classifier

The scanning code classifies stickers with a nearest-centroid classifier in
`tools/classifier.py`. The classifier uses each sample's normalized red and green
chroma (`r` and `g`) and is trained separately for the Pi and H7 cameras.

Training data lives under `datapoints/<camera>/<color>/`. Capture every color
with the fixed camera lighting and cube position that will be used for the real
scan. The existing `h7_points.txt` and `pi_points.txt` files contain six sample
positions for the two visible sticker columns:

- The first three points belong to the first color.
- The last three points belong to the second color.
- The paired colors are distinct and must match the names used by `faces` in
  `cube_scan.py`.

From the repository root, arrange the cube so the six points correspond to the
two colors in the command, capture or save an image from that camera, and then
collect the pair:

```sh
python tools/sample_point.py h7 h7_points.txt h7_capture.jpg red blue
```

The image default is `h7_points.jpg` beside `h7_points.txt`. To use a different
capture, pass it explicitly as shown. Repeat this process for enough color
pairs to give every color several samples, and keep the cube, lighting, and
camera presets fixed while collecting each camera's training set.

For Pi data, use the same form with `pi`, `pi_points.txt`, and a Pi capture:

```sh
python tools/sample_point.py pi pi_points.txt pi_capture.jpg red blue
```

The pair command writes three samples for each color to
`datapoints/h7/<color>/` or `datapoints/pi/<color>/`. Reuse a pair's explicit
image when adding samples for one or both colors.

For the H7 camera, `Camera_Modules/h7camera.py` can capture a frame or a
five-frame training set:

```sh
python Camera_Modules/h7camera.py h7_capture.jpg
python Camera_Modules/h7camera.py red
```

For the Pi camera, use the BeagleY-AI setup and capture module:

```sh
python Camera_Modules/pi2_1cameraV2.py pi_capture.jpg
python Camera_Modules/pi2_1cameraV2.py red
```

The labeled capture form writes `red1.jpg` through `red5.jpg` under `h7/` or
`pi/`. To sample all JPEGs in a folder using one point file, use:

```sh
python tools/sample_point.py --points h7_points.txt h7/
python tools/sample_point.py --points pi_points.txt pi/
```

This writes `_samples.json`, `_values.json`, and `_samples.jpg` beside every
input image. It does not copy those batch values into `datapoints/<camera>/`;
use the paired-color form above to create the classifier's training JSON files.

For a single image, create a sidecar with the image stem (for example,
`capture.txt` beside `capture.jpg`) containing `(x, y)` pairs, then run:

```sh
python tools/sample_point.py capture.jpg
```

The H7 uses a 7-pixel sample window and the Pi uses an 11-pixel window. A
numbered `_samples.jpg` is useful for checking that the points land in the
center of each sticker; `_values.json` contains the compact `(r, g)` values.

Build or inspect the classifier by averaging all `*_values.json` points in each
camera's color folders:

```sh
python tools/classifier.py
python tools/classifier.py 0.12 0.32
```

The default camera in `classifier.py` is `h7`. Change `CAMERA = "h7"` to
`CAMERA = "pi"` to inspect or use the Pi model interactively. `cube_scan.py`
loads both models itself and selects one for each camera's sample.

## Demo: checking that the solutions are correct

`python/tools/demo.py` scrambles a cube, solves it through the real robot protocol
(`cube_solver --dry-run`), then applies the solution with `cube_robot.facelets` and checks the
cube is solved. `cube_robot.facelets` is an independent 3D-geometry cube model that shares no
code with the solver.

```sh
cd python
python3 tools/demo.py                              # random 25-move scramble, with cube nets
python3 tools/demo.py --scramble "R U R' U' F2 D"  # your own scramble
python3 tools/demo.py --state <54 letters>         # a physical cube you typed in
python3 tools/demo.py --count 500 --quiet          # bulk run with summary
```

`build/solver/twophase --scramble "<moves>" --net` prints the state a scramble produces.

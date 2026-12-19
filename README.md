# Spider Robot — MuJoCo simulation, gait training and ESP32 firmware

8-servo spider quadruped (AINZX case): ESP32 + PCA9685 + 8 × MG90S (hip + knee per leg) + 0.96" OLED +
2 × 18650 + 5 V booster. Built from the Blender CAD `..\sprider robot 2.blend`. Gaits are tuned and
**trained** in simulation, then exported as tables (`gaits.h`) for the ESP32.

Same workflow as `D:\HARDWARE_PROJECTS\QUDRAPEL 4 SERVO`, extended from 4 to 8 servos.

## Setup (uv)

```powershell
cd "D:\HARDWARE_PROJECTS\Spider Robot\Spider robot sim"
uv sync
```

## Run

| Command | What it does |
|---|---|
| `uv run spider_sim.py` | 3D viewer, drive the robot with the keyboard |
| `uv run spider_sim.py --demo` | viewer plays the first-test sequence automatically |
| `uv run spider_sim.py --test all --seconds 4` | headless test: distance, turn, tilt, lowest body height, peak torque per move |
| `uv run spider_sim.py --render all --seconds 3` | 6-frame PNG strip per move in `renders/` |
| `uv run tools/train_gait.py` | **train** the walk and turn gaits (cross-entropy method) → `trained_gaits.json` |
| `uv run spider_sim.py --export-arduino` | writes `gaits.h` (here and in `firmware/robot_player/`) using the trained gaits |
| `uv run tools/check_demo.py` | runs the demo sequence headless, reports any fall |
| `uv run tools/build_model.py` | rebuilds `spider.xml` from `geometry_from_cad.json` |

**Viewer keys:** `1` walk · `2` back · `3` turn left · `4` turn right · `5` hi · `6` dance · `7` sit ·
`8` nap · `9` float · `Q` push-ups · `W` bow · `E` wiggle · `T` stretch · `0` stand · `D` demo ·
`+`/`-` speed · `R` reset

## Moves

| Move | What the robot does |
|---|---|
| walk / back | diagonal trot: hips swing the feet, knees lift the swinging feet out and up |
| left / right | right legs walk forward, left legs backward (or the reverse) → turns on the spot |
| hi | steps FL + BR forward so the body sits on three feet, lifts the front-right foot and waves |
| dance | sways left/right (one side squats), bounces on every beat, wiggles the hips, 120 bpm |
| sit | back corners lower, front feet step forward → nose up |
| nap | all knees fold out → body lies on the floor |
| float | slow wave travels around the body, like floating on water |
| pushup | front corners dip and rise once a second |
| bow | front lowers, front feet reach forward, holds |
| wiggle | fast hip shimmy in place |
| stretch | front feet reach forward, back feet back, rear lowers, then slow breathing |
| stand | every servo at 90 |

Every move eases in from the previous pose over 1 s (`MovePlayer`); the firmware does the same.

**X stance (`HIP_SPLAY_DEG = 25`).** Every move adds +25° to the front hips and −25° to the back hips, so
the legs point diagonally like a real spider. With all legs straight out sideways the front and back feet
on one side are only ~19 mm apart and **collide** in walk, back, turns, dance and hi (found with the real
CAD meshes). Splayed, the closest they ever get is ~25 mm (during walk), it also halves the servo torque
and doubles walking speed. Horns are still fitted at 90° with the leg straight out sideways — the robot
moves into the X stance itself.

**Leg clearance check (real meshes).** The MuJoCo model only collides the toes with the floor, so it
cannot see legs hitting each other. After changing any gait:

```powershell
uv run tools/dump_trajectories.py
```
then run `tools/check_leg_clearance_blender.py` inside Blender with `sprider robot 2.blend` open.
Every move must report `OK - no contact`.

## Files

```
spider.xml               MJCF model (generated): bodies, hinge joints, masses, toe contacts, motors, sensors
spider_sim.py            PID servo model, all moves, viewer, tests, renderer, Arduino export
trained_gaits.json       walk/turn gaits found by tools/train_gait.py (loaded automatically)
gaits.h                  generated gait tables (copy also in firmware/robot_player/)
geometry_from_cad.json   joint positions, shaft axes, toe geometry, link masses/inertia from the CAD
meshes/                  SIMULATION ONLY - visual meshes in metres (includes servos, battery, boards). Do not print.
print_stl/               the parts to 3D-PRINT (millimetres, plastic only - no electronics):
                           Body x1, Battery_Box x1, Electronics_Tray x1, Top_Cover x1,
                           Femur_FL_and_BR_print_x2, Femur_FR_and_BL_print_x2 (mirror of the first),
                           Foot_print_x4 (all four feet are identical)
firmware/robot_player/   ESP32 gait player: Wi-Fi phone remote + Serial + OLED faces + trims
firmware/servo_center/   centre all 8 servos, direction test, save trims  (run this first)
tools/                   training, demo check, model builder
renders/                 PNG strips of every move
```

## Model

- Frame: origin on the floor under the body centre, **+Y = front (OLED face)**, +X = right, +Z = up.
- Hip joints: vertical axis on the hip servo shafts at (±30, ±32, 60) mm. **0 = leg straight out sideways, + = foot forward.**
- Knee joints: horizontal axis on the knee servo shafts at (±71, ±33.8, 42) mm. **0 = foot straight down, + = toe swings out and up.**
- Same sign on all 4 legs in the sim; `SERVO_SIGN` maps it to each real servo.
- Toe contact: capsule r = 5 mm (the rounded tip of the triangle foot). Friction 0.7.
- Mass 0.371 kg: body + case + electronics + 2 × 18650 + 4 hip servos 270 g, each femur 5 g, each foot + knee servo 20 g.

## Servo / PID

Each MG90S is a torque motor driven by `ServoPID` in `spider_sim.py`:

| Parameter | Value | Meaning |
|---|---|---|
| `kp` | 2.2 N·m/rad | stiffness |
| `ki` | 1.0 N·m/(rad·s) | removes steady error under load (clamped ±0.06 N·m) |
| `kd` | 0.010 N·m/(rad/s) | damping on measured speed |
| `torque_max` | 0.19 N·m | MG90S stall at 5 V |
| `speed_max` | 10.5 rad/s | 0.1 s / 60° |

The firmware has no feedback from the servos (each MG90S runs its own internal position loop), so it
reproduces the same behaviour with the 1 s blend between moves and a 400 °/s slew limit per servo.

## ESP32 firmware

1. Install libraries: **Adafruit PWM Servo Driver Library**, **Adafruit SSD1306**, **Adafruit GFX**. Board: **ESP32 Dev Module**.
2. Flash `firmware/servo_center` → every servo goes to 90. Fit the horns: hip = leg straight out sideways, knee = foot straight down. Type `t` and check every joint moves its `+` way (hip: foot forward, knee: toe out and up). Trim with `trim <ch> <deg>`, save with `s`.
3. Flash `firmware/robot_player`. Servos stay limp until the first command.
4. Phone: join Wi-Fi **SpiderBot** (password `spider123`), open **http://192.168.4.1** → buttons for every move, speed, servos off.
   Or Serial Monitor 115200 baud: `walk`, `dance`, `speed 0.5`, `help`, …

Mounting inside the case: PCA9685 and booster on foam tape on the tray; the **ESP32 is stuck to the inside
of the cover top with 1 mm double-sided foam tape** (leave slack in its wires — it lifts off with the
cover). Booster USB-A → short right-angle cable → ESP32 USB powers the ESP32.

PCA9685 channels: `0 FR hip · 1 FR knee · 2 FL hip · 3 FL knee · 4 BR hip · 5 BR knee · 6 BL hip · 7 BL knee`.
If a joint moves the wrong way, flip its sign in `SERVO_SIGN` (`spider_sim.py`) **and** `SIGN[]` (`servo_center.ino`), then re-export `gaits.h`.

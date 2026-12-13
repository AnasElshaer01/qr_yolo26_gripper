# QR-Cube Picking Robot (YOLO26 + QR + ESP32)

A mobile robot drives through free space using 4 ultrasonic sensors, finds cubes
labelled with QR codes using a webcam, works out where each cube is in 3-D, drives
into arm reach and picks it with a 6-servo arm. Everything else is an obstacle and is avoided.

```
webcam ─► QR detect + pose (solvePnP) ─┐
       └► YOLO26 objects ──────────────┼─► scene: targets / obstacles ─► mission state machine ─► robot
ESP32 ultrasonic F/L/R/B (SENS) ───────┘        (tracked, smoothed)      EXPLORE → APPROACH → PICKING
                                                                          + arm inverse kinematics
```

* **Target**: a QR whose ID is in `config/object_registry.json` with `"allowed_action": "PICK"`.
* **Obstacle**: any YOLO object without a pickable QR, any QR marked `IGNORE` or unknown, and anything the ultrasonics see.
* **Coordinates**: the QR has a known printed size, so its 4 corners give its distance and orientation (`cv2.solvePnP`).
  The cube centre is half a cube behind the label, then moved from the camera frame to the arm base frame
  (`X` forward, `Y` left, `Z` up, mm, origin on the floor under the arm's base axis).

---

## Contents
1. [Install (first time only)](#1-install-first-time-only)
2. [Activate the Python environment (every new terminal)](#2-activate-the-python-environment-every-new-terminal)
3. [All run modes at a glance](#3-all-run-modes-at-a-glance)
4. [Mode A: virtual (no QR printout, no webcam, no robot)](#mode-a-virtual)
5. [Mode B: webcam test (no robot)](#mode-b-webcam-test)
6. [Mode C: full robot (ESP32)](#mode-c-full-robot)
7. [Command-line options](#7-command-line-options)
8. [Tools and tests](#8-tools-and-tests)
9. [Configuration and calibration](#9-configuration-and-calibration)
10. [ESP32 firmware, wiring and protocol](#10-esp32-firmware-wiring-and-protocol)
11. [Troubleshooting](#11-troubleshooting)

---

## 1. Install (first time only)

You need **Python 3.11 or 3.12 (64-bit)** and an internet connection for the first install.

**macOS / Linux**
```bash
cd ~/Downloads/qr_yolo26_gripper          # go to the project folder
python3 -m venv .venv                     # create the virtual environment
source .venv/bin/activate                 # activate it
python -m pip install --upgrade pip
python -m pip install -r requirements.txt # ultralytics, opencv-python, numpy, pyserial
```

**Windows (PowerShell)**
```powershell
cd $HOME\Downloads\qr_yolo26_gripper
py -3.11 -m venv .venv
.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
python -m pip install -r requirements.txt
```
If PowerShell blocks the activate script, run once:
`Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`, or use Command Prompt: `.venv\Scripts\activate.bat`.

**Shortcut (macOS / Linux):** `./start.sh` creates `.venv`, installs the requirements when they change and
runs `main.py`. Any option works with it, e.g. `./start.sh --virtual`.

The YOLO model `yolo26n.pt` is already in the folder (it is downloaded automatically if missing).

## 2. Activate the Python environment (every new terminal)

| System | Activate | Leave |
|---|---|---|
| macOS / Linux (zsh, bash) | `source .venv/bin/activate` | `deactivate` |
| Windows PowerShell | `.venv\Scripts\Activate.ps1` | `deactivate` |
| Windows Command Prompt | `.venv\Scripts\activate.bat` | `deactivate` |

Run the command **inside the project folder**. When it is active, the prompt starts with `(.venv)`.
Check with `which python` (macOS/Linux) or `where python` (Windows): it should point into `.venv`.

All commands below assume the environment is active and you are in the project folder.

## 3. All run modes at a glance

| Mode | Command | Needs | What happens |
|---|---|---|---|
| **A. Virtual** | `python main.py --virtual` | nothing | Simulated room, robot and QR cubes; full mission runs on rendered images |
| **B1. Webcam test, printed QR** | `python main.py` | webcam + printed label | Real detection; commands printed, not sent |
| **B2. Webcam test, QR on phone** | `python main.py --qr-size 30` | webcam + phone | Same as B1, QR shown on a phone screen |
| **B3. Webcam test, fake ultrasonics** | `python main.py --sim-sensors 25,80,40,100` | webcam | Same as B1 with fixed sensor readings to test avoidance |
| **C. Full robot** | `python main.py --mode full` | webcam + ESP32 robot | Drives, reads ultrasonics, moves the arm |

Keys in the video window (all modes): **`q`** quit · **`p`** pause/resume (stops the wheels) ·
**`r`** new random layout (virtual mode only). `Ctrl+C` in the terminal also stops the program.

### What the terminal shows
Every mode prints tagged lines:

| Tag | Meaning |
|---|---|
| `[DETECT]` | QR cube found: ID, pixel position, position in camera and robot coordinates (mm), distance, bearing, cube rotation, confirmed or not |
| `[OBSTACLE]` | something to avoid (YOLO object, `IGNORE`/unknown QR), its zone `LEFT/CENTER/RIGHT` and `NEAR` |
| `[STATE]` | mission state changes `EXPLORE → APPROACH → PICKING` |
| `[ACTION]` | decision: `FORWARD`, `TURN_LEFT`, `VEER_RIGHT`, `REVERSE`, `SCAN`, `ALIGN_LEFT`, `APPROACH_FORWARD`, `APPROACH_REVERSE`, `HOLD`, `PICK` ... with wheel speeds |
| `[IK]` | arm solution: joint angles and the 6 servo angles |
| `[TX]` / `[RX]` | serial lines to / from the ESP32 (in test/virtual mode: `(test mode: not sent)`) |
| `[SENSORS]` | ultrasonic readings front/left/right/back in cm (full and virtual mode) |
| `[WARN]` / `[ERROR]` | problems, e.g. cube out of arm reach |

Example:
```
[DETECT]   ITEM_001 (red_cube) PICKABLE | px (642, 401) side 88px | camera (x=+4, y=+61, z=+262) mm |
           base (x=+205, y=-4, z=+24) mm | dist 205mm bearing -1.1deg | yaw +3deg label on side | CONFIRMED
[STATE]    EXPLORE -> APPROACH: confirmed ITEM_001 at 205 mm, bearing -1.1 deg
[ACTION]   PICK ITEM_001 (red_cube) cube centre (x=+205, y=-4, z=+24) mm ...
[IK]       approach -90deg | joints base -1.1 shoulder ... | servo [89, 39, 42, 9, 91, 90]
[TX]       ARM 89 39 42 9 91 90    (test mode: not sent)
```

---

<a id="mode-a-virtual"></a>
## Mode A: virtual (no QR printout, no webcam, no robot)

```bash
source .venv/bin/activate
python main.py --virtual
```

A 3 × 3 m room is rendered from the robot's camera (same mounting and field of view as in `config/settings.py`) and
fed through the **real** QR detector, pose estimation, mission logic and inverse kinematics. The room contains:

* **10 QR cubes**: the 3 from `object_registry.json` plus 5 extra `PICK` cubes (`SIM_PICK_01..05`) and 2 extra
  `IGNORE` cubes (`SIM_IGNORE_01..02`). The extra ones exist only in virtual mode; the JSON file is not changed.
* **Up to 8 obstacles**: cardboard boxes, storage bins, buckets, crates, toolboxes, pillars and shelves, in random
  places with enough room between them for the robot to pass.

Obstacles are drawn in 3-D, block the robot (it cannot drive through them) and are measured by the simulated
ultrasonic sensors. The camera finds them too: YOLO (a COCO model) cannot recognise rendered shapes, so in virtual
mode a colour detector (`vision/color_obstacle_detector.py`) finds every coloured object and reports it in the same
format as YOLO. They show up as `[OBSTACLE] blue obstacle ... zone CENTER NEAR -> avoid` and as red/orange boxes in
the video. The robot explores, avoids walls and obstacles, treats the `IGNORE` cubes as obstacles, approaches the
`PICK` cubes and picks them; picked cubes disappear. When all are collected a new layout appears. A mini-map (top
right) shows the robot, its camera view, the obstacles (coloured blocks) and the cubes (green = PICK, red = IGNORE).

The room size, number of obstacles and number of extra cubes are set in `config/settings.py`
(`VIRTUAL_ARENA_MM`, `VIRTUAL_OBSTACLES`, `VIRTUAL_EXTRA_PICK_CUBES`, `VIRTUAL_EXTRA_IGNORE_CUBES`).

Variations:
```bash
python main.py --virtual --seed 3          # same cube layout every run
python main.py --virtual --headless        # terminal output only, no window
```

<a id="mode-b-webcam-test"></a>
## Mode B: webcam test (no robot)

Nothing is sent to hardware: every command that would go to the ESP32 is printed as `[TX] ... (test mode: not sent)`
and the arm sequence is simulated step by step. Ultrasonics count as "clear" unless faked with `--sim-sensors`.

**B1 – printed QR label**
```bash
python -m tools.make_qr_labels   # creates labels/ITEM_001.png, ITEM_002.png, ITEM_003.png
# print at 100 % scale, check the black square is 40 mm, stick it on a 50 mm cube
python main.py
```

**B2 – QR on a phone screen (no printing)**
```bash
python -m tools.make_qr_labels   # then send labels/ITEM_001.png to your phone and open it
python main.py --qr-size 30      # 30 = black square size on the phone screen in mm (measure it with a ruler)
```
The size must be right, otherwise distances are wrong (half the size → half the distance).

**B3 – fake ultrasonic readings** (front, left, right, back in cm) to see the avoidance decisions:
```bash
python main.py --sim-sensors 25,80,40,100   # obstacle ahead, more room left -> TURN_LEFT
python main.py --sim-sensors 20,10,12,100   # boxed in -> REVERSE
```

Other useful options:
```bash
python main.py --no-yolo      # QR only, faster on slow laptops (no YOLO obstacles)
python main.py --camera 1     # use a second / external webcam
python main.py --headless     # no video window
./start.sh                    # same as "python main.py" (installs requirements if needed)
```

What to try: hold the cube far away → `APPROACH_FORWARD`; off to one side → `ALIGN_LEFT` / `ALIGN_RIGHT`;
very close → `APPROACH_REVERSE`; 12–23 cm in front of the arm and held still → `PICK` with coordinates and servo
angles. After a simulated pick the same cube can be picked again after 8 s (`TEST_FORGET_COLLECTED_S`).

<a id="mode-c-full-robot"></a>
## Mode C: full robot (ESP32)

1. Flash the firmware (section 10) and connect the ESP32 with a USB **data** cable.
2. Find the serial port:
   ```bash
   python -m serial.tools.list_ports
   ```
   macOS: `/dev/cu.usbserial-XXXX` or `/dev/cu.SLAB_USBtoUART` · Linux: `/dev/ttyUSB0` · Windows: `COM5`.
3. Run:
   ```bash
   python main.py --mode full                                   # port detected automatically
   python main.py --mode full --port /dev/cu.usbserial-0001     # macOS, explicit port
   python main.py --mode full --port COM5                       # Windows
   python main.py --mode full --no-yolo                         # faster, ultrasonic + QR only
   ```
   Or set `SERIAL_PORT` in `config/settings.py`.

On start the PC sends `PING`, waits for `PONG`, stops the wheels and moves the arm home. The wheels stop if the
ultrasonic data is older than 0.5 s, if the PC stops sending, or when `p` / `q` / `Ctrl+C` is pressed.

**Bring-up order (do not skip):**
1. Flash with **servos and motors unpowered**. Check with the serial console (section 8) that `PING` → `PONG`
   and that `SENS` lines show sensible distances.
2. Run Mode B until detections, coordinates and decisions look right.
3. Wheels lifted off the ground: `--mode full`, check wheel directions (`INVERT_LEFT/RIGHT` in the sketch) and turns.
4. Power the servos, check the home pose, then single `ARM` commands, then one full pick at low speed.

---

## 7. Command-line options

| Option | Default | Description |
|---|---|---|
| `--mode test\|full` | `test` (`MODE` in settings) | `test` = no hardware, `full` = ESP32 robot |
| `--virtual` | off | simulated room, robot and cubes (cannot be combined with `--mode full`) |
| `--seed N` | random | virtual mode: repeat the same layout |
| `--qr-size MM` | 40 (`QR_SIZE_MM`) | QR black-square side for all IDs, e.g. on a phone |
| `--sim-sensors F,L,R,B` | none (clear) | test mode: fake ultrasonic readings in cm |
| `--port PORT` | `auto` | ESP32 serial port in full mode |
| `--camera N` | 0 | webcam index |
| `--no-yolo` | YOLO on | QR detection only |
| `--headless` | window on | no video window |
| `-h`, `--help` | | show all options |

## 8. Tools and tests

```bash
python -m tools.make_qr_labels                      # labels for all IDs in the registry -> labels/*.png
python -m tools.make_qr_labels ITEM_005 --size 30   # one label, 30 mm
python -m tools.calibrate_camera --cols 9 --rows 6 --square 25   # webcam calibration (chessboard)
python -m tests.test_geometry                       # offline checks: pose, inverse kinematics, mission
python -m serial.tools.list_ports                   # list serial ports
python -m serial.tools.miniterm /dev/cu.usbserial-0001 115200   # talk to the ESP32 by hand (Ctrl+] to exit)
```
In `miniterm` type `PING`, `HOME`, `ARM 90 120 30 60 90 90`, `DRIVE 100 100`, `STOP` to test the firmware by hand.

**Camera calibration:** print a chessboard with 10 × 7 squares (= 9 × 6 inner corners), measure one square in mm.
Show it at different angles and distances, press `c` to capture (at least 10), `k` to compute and save
`config/camera_calibration.json`, `q` to quit. Without it, distances can be off by about 5–10 %.

**Add a new cube:** add an entry to `config/object_registry.json`, e.g.
```json
"ITEM_004": { "name": "green_cube", "allowed_action": "PICK", "grip_profile": "STANDARD", "cube_size_mm": 50, "qr_size_mm": 40 }
```
then `python -m tools.make_qr_labels ITEM_004`. Use `"allowed_action": "IGNORE"` for cubes the robot must avoid.

## 9. Configuration and calibration

All settings are in `config/settings.py`. Values marked **MEASURE** must be measured on the robot, values marked
**CALIBRATE** must be checked with the arm moving slowly.

| Group | Settings |
|---|---|
| Camera mounting (MEASURE) | `CAMERA_POSITION_MM`, `CAMERA_PITCH_DEG`, `CAMERA_YAW_DEG`, `CAMERA_HFOV_DEG` |
| Objects | `QR_SIZE_MM`, `CUBE_SIZE_MM`, `CONFIRM_FRAMES`, `CONFIDENCE`, `USE_YOLO` |
| Navigation | `US_STOP_CM`, `US_SIDE_MIN_CM`, `SPEED_*`, `REACH_MIN_MM`, `REACH_MAX_MM`, `ALIGN_TOLERANCE_DEG` |
| Arm geometry (MEASURE) | `ARM_SHOULDER_HEIGHT_MM`, `ARM_UPPER_LEN_MM`, `ARM_FORE_LEN_MM`, `ARM_TOOL_LEN_MM` |
| Servos (CALIBRATE) | `SERVO_CONFIG` (zero, direction, min, max), `GRIPPER_OPEN_DEG`, `GRIPPER_CLOSED_DEG`, `POSE_HOME`, `POSE_DEPOSIT` |
| Serial | `SERIAL_PORT`, `BAUD_RATE`, `ARM_MOVE_TIMEOUT_S` |

At start-up the program prints the floor range the camera can see and warns if it does not cover the arm's
reach window. Keep the firmware's `SERVO_MIN/MAX` and `HOME_POSE` in step with `SERVO_CONFIG` and `POSE_HOME`.

## 10. ESP32 firmware, wiring and protocol

**Flash:** Arduino IDE → install the *esp32* board package (Boards Manager) and the **ESP32Servo** library
(Library Manager) → open `firmware/esp32_controller/esp32_controller.ino` → select your ESP32 board and port →
Upload. The Serial Monitor (115200 baud, "Newline") should show `READY` and `SENS ...` lines.

| Part | ESP32 pins (change in the sketch) |
|---|---|
| Servos base, shoulder, elbow, wrist pitch, wrist roll, gripper | 13, 14, 27, 26, 25, 33 |
| Ultrasonic TRIG front, left, right, back | 4, 16, 17, 5 |
| Ultrasonic ECHO front, left, right, back (**5 V → use a 1k/2k divider**) | 34, 35, 36, 39 |
| Motor driver left ENA/IN1/IN2, right ENB/IN3/IN4 (L298N / TB6612) | 32/18/19, 23/21/22 |

Power the servos and motors from separate regulated supplies with a common GND to the ESP32, never from the ESP32's
own 5 V / 3.3 V pins, and fit a physical power cut-off switch.

Serial protocol (115200 baud, one line per message):

| PC → ESP32 | Reply |
|---|---|
| `PING` | `PONG` |
| `DRIVE <left> <right>` (−255..255, resend at least every 0.6 s) | — (watchdog stops wheels) |
| `STOP` | `OK STOP` |
| `ARM <base> <shoulder> <elbow> <wrist_pitch> <wrist_roll> <gripper>` (servo deg) | `OK ARM`, then `DONE ARM` |
| `HOME` | `OK HOME`, then `DONE ARM` |

The ESP32 streams `SENS <front> <left> <right> <back>` (cm, −1 = no echo) every 100 ms and stops the wheels by itself
when driving towards something closer than 12 cm (`EVT BLOCKED_FRONT/BACK`), when DRIVE commands stop arriving
(`EVT WATCHDOG_STOP`), and whenever the arm moves.

## 11. Troubleshooting

| Problem | Fix |
|---|---|
| `source: no such file .venv/bin/activate` | You are not in the project folder, or `.venv` is missing: run the install steps in section 1 |
| `ModuleNotFoundError: cv2 / ultralytics / serial` | Environment not active (`source .venv/bin/activate`) or run `pip install -r requirements.txt` |
| `Could not open camera index 0` | macOS: System Settings → Privacy & Security → Camera → allow Terminal / VS Code. Try `--camera 1` |
| QR seen but never `CONFIRMED` | Hold it still, better light, larger QR, or lower `CONFIRM_FRAMES` |
| Distances clearly wrong | Wrong `--qr-size` / `QR_SIZE_MM`, or calibrate the camera |
| `[WARN] camera does not see the whole reach window` | Tilt the camera further down or update `CAMERA_*` / `REACH_*` settings |
| `IK failed ... out of reach` | Arm lengths / reach window wrong in settings, or the cube is too far to the side |
| `No ESP32 serial port found` | Use a data USB cable, install the CP210x / CH340 driver, pass `--port` |
| `ESP32 did not answer PING` | Firmware not flashed, wrong port, or Serial Monitor still open (close it) |
| Slow frame rate | `--no-yolo`, or lower `FRAME_WIDTH` / `FRAME_HEIGHT` in settings |

## Project layout
- `main.py` — entry point (all modes)
- `start.sh` — creates `.venv`, installs requirements, runs `main.py`
- `config/` — `settings.py` (all tuning), `object_registry.json` (QR IDs → PICK / IGNORE)
- `vision/` — camera, QR detector, YOLO26, `pose.py` (camera → 3-D → robot frame), `scene.py` (targets/obstacles,
  tracking), `virtual_world.py` + `color_obstacle_detector.py` (virtual mode)
- `kinematics/arm_ik.py` — 6-servo arm inverse kinematics and pick sequence
- `decision/` — `mission.py` (state machine), `navigation.py` (ultrasonic wandering), `engine.py` (registry rule)
- `communication/` — `serial_client.py` (protocol), `robot.py` (simulated / serial robot)
- `firmware/` — ESP32 sketch · `tools/` — QR labels, camera calibration · `tests/` — offline checks

## Limitations / safety
- `yolo26n.pt` is a general COCO model; it finds common objects (bottles, chairs, people) as obstacles, not your
  cubes — cubes are found by their QR. Train a custom model if you need other obstacle classes.
- Ultrasonics only see what is at sensor height; low objects rely on the camera.
- Use a physical motor-power cutoff. `STOP` is not a safety-rated emergency stop.

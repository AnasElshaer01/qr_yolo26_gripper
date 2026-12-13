# Learning guide: how the QR-cube picking robot works

This guide explains the project from the top down: first the big picture, then each main box, then how one
cube gets picked from start to finish. The [README](README.md) is the "how to run it" manual; this file is the
"how it works" explanation.

---

## 1. The most important idea: two computers, two programs

The robot is run by **two separate computers**, each running its **own program**:

| | Laptop (the "brain") | ESP32 (the "spinal cord") |
|---|---|---|
| Program | Everything in Python: `main.py`, `vision/`, `decision/`, `kinematics/`, `communication/` | **Only** `firmware/esp32_controller/esp32_controller.ino` |
| Language | Python 3 | C++ (Arduino) |
| Does | Camera, QR + YOLO detection, 3-D position, deciding what to do, arm maths | Moves motors and servos, reads ultrasonic sensors, safety stops |
| How it gets there | You run it: `python main.py --mode full` | You **flash** (upload) it once with the Arduino IDE |
| Knows about QR codes? | Yes | No, it only obeys simple text commands |

**The Python code is never copied to the ESP32.** An ESP32 is a small microcontroller (520 KB RAM, no
operating system). It cannot run Python, OpenCV or YOLO. So the heavy work stays on the laptop, and the ESP32
does only small, fast, time-critical jobs.

The two are joined by a **USB cable**, which works as a serial port. They talk by sending short lines of text,
for example `DRIVE 150 150` or `SENS 45 80 30 120`.

```
 ┌─────────────────────────── LAPTOP (Python) ───────────────────────────┐
 │                                                                       │
 │  webcam ─► VISION ─► SCENE ─► DECISION ─► KINEMATICS ─► COMMUNICATION │
 │                                                              │   ▲    │
 └──────────────────────────────────────────────────────────────┼───┼────┘
                                          USB serial, 115200 baud │   │
                              "DRIVE 150 150", "ARM 90 120 ..."   ▼   │  "SENS 45 80 30 120", "DONE ARM"
 ┌─────────────────────────── ESP32 (Arduino C++) ───────────────────────┐
 │   command parser ─► wheel motors (L298N)      ultrasonic x4 ─► SENS   │
 │                 └─► 6 arm servos              safety: watchdog, 12 cm │
 └───────────────────────────────────────────────────────────────────────┘
```

---

## 2. How code gets onto the ESP32 (deployment)

You do this **once**, and again only when you change the `.ino` file:

1. Install the **Arduino IDE**.
2. Boards Manager → install **esp32** (by Espressif). This adds the compiler for the ESP32 chip.
3. Library Manager → install **ESP32Servo** (by Kevin Harrington).
4. Open `firmware/esp32_controller/esp32_controller.ino`.
5. Tools → Board → your ESP32 (e.g. *ESP32 Dev Module*); Tools → Port → the USB port
   (macOS: `/dev/cu.usbserial-...` or `/dev/cu.SLAB_USBtoUART`).
6. Click **Upload**. The IDE compiles the C++ into machine code and writes it to the ESP32's flash memory.
7. Open Serial Monitor (115200 baud, "Newline"). You should see `READY`, then `SENS ...` lines 10 times a second.
   Type `PING`; it answers `PONG`.
8. **Close the Serial Monitor.** Only one program can use the port at a time, and Python needs it now.

The program stays in flash. Each time the ESP32 gets power it starts `setup()` and then repeats `loop()`
forever. It doesn't need the laptop to boot.

Then, on the laptop:

```bash
source .venv/bin/activate
python main.py --mode full          # finds the port, sends PING, waits for PONG, homes the arm
```

What happens when Python connects (`communication/robot.py` → `SerialRobot.connect`):

```
Python opens the port ──► ESP32 resets (normal for USB serial) ──► wait 2 s
Python: "PING"        ──► ESP32: "PONG"         (firmware is there and baud rate is right)
Python: "STOP"        ──► ESP32: "OK STOP"
Python: "ARM 90 120 30 60 90 90" ──► "OK ARM" ... "DONE ARM"   (arm goes to home pose)
```

> **Settings live in two places.** Servo pins, limits and the home pose are written in **both**
> `config/settings.py` (Python) and at the top of the `.ino` file (firmware). If you change one, change the other
> and re-upload the firmware.

---

## 3. High-level design

### 3.1 The layers

The laptop code is a **pipeline**. Each frame from the camera goes through the same boxes, in order:

```
 ┌──────────┐   ┌──────────────┐   ┌─────────┐   ┌──────────┐   ┌────────────┐   ┌───────────────┐
 │  CAMERA  │──►│  DETECTORS   │──►│  SCENE  │──►│ MISSION  │──►│ KINEMATICS │──►│ ROBOT (comms) │
 │ (frame)  │   │ QR + YOLO    │   │ targets │   │ state    │   │ IK: xyz →  │   │ Serial / Sim  │
 │          │   │              │   │obstacles│   │ machine  │   │ servo deg  │   │               │
 └──────────┘   └──────────────┘   └─────────┘   └──────────┘   └────────────┘   └───────────────┘
   vision/        vision/            vision/       decision/      kinematics/      communication/
   camera.py      qr_detector.py     scene.py      mission.py     arm_ik.py        robot.py
                  yolo_detector.py   pose.py       navigation.py                   serial_client.py
                                                   engine.py
```

`main.py` is the conductor: a `while True` loop that runs this pipeline about 10–30 times a second and draws the
preview window.

### 3.2 Design principles worth noticing

1. **Brain / reflex split.** Slow, smart decisions are made on the laptop. Fast safety reflexes run on the ESP32,
   so it still stops the wheels even if Python freezes or the cable comes out.
2. **One interface, swappable backends.** `RobotBase` has two versions: `SimulatedRobot` (prints commands) and
   `SerialRobot` (sends them to the ESP32). The mission code doesn't know which one it is talking to. That is how
   the same logic runs in test mode, virtual mode and full mode.
3. **The registry decides, not the code.** Which QR codes to pick is set in `config/object_registry.json`, not
   in Python. To add a new cube, edit the JSON; no code changes.
4. **All numbers in one place.** Every distance, speed and angle is in `config/settings.py`.
5. **Don't trust a single frame.** A QR code must be seen in 5 frames in a row (`CONFIRM_FRAMES`), and its
   position must stay steady, before the arm moves.

### 3.3 Three run modes, same pipeline

| Mode | Command | Camera input | Robot backend | Sensors from |
|---|---|---|---|---|
| Virtual | `python main.py --virtual` | Rendered 3-D room (`virtual_world.py`) | `SimulatedRobot` (moves the virtual robot) | Simulated ray casts |
| Test | `python main.py` | Real webcam | `SimulatedRobot` (prints `[TX]`) | None, or `--sim-sensors` |
| Full | `python main.py --mode full` | Real webcam | `SerialRobot` → ESP32 | Real HC-SR04 via `SENS` lines |

Only **full** mode uses the ESP32. Virtual and test mode need no hardware at all.

---

## 4. The main boxes, one by one

### Box 1: Camera (`vision/camera.py`)
Opens the webcam with OpenCV and returns one image (a `numpy` array of pixels) per call. In virtual mode,
`VirtualWorld.render()` produces the image instead.

### Box 2: Detectors (`vision/qr_detector.py`, `vision/yolo_detector.py`, `vision/color_obstacle_detector.py`)
- **QR detector**: finds QR codes, decodes their text (e.g. `ITEM_001`) and returns the **4 corner pixels**.
  It tries two OpenCV detectors because each succeeds on different images.
- **YOLO26** (`yolo26n.pt`): a neural network trained on the COCO dataset. It finds everyday objects (person,
  chair, bottle...) and returns boxes. Here they're used **as obstacles**, not targets.
- **Colour detector** (virtual mode only): finds coloured objects in the rendered room, because YOLO doesn't
  recognise drawn boxes.

### Box 3: Pose: from pixels to millimetres (`vision/pose.py`)
This is the maths core of the vision side.
- The QR's real size is known (40 mm), so its 4 corners in the image give its **distance and angle**. This uses
  OpenCV `solvePnP` ("Perspective-n-Point").
- The cube centre is half a cube edge (25 mm) **behind** the label.
- The camera is mounted at a known place and tilt on the robot (`CAMERA_POSITION_MM`, `CAMERA_PITCH_DEG`). A
  fixed rotation + translation converts "where it is relative to the camera" into "where it is relative to the
  arm base".

```
 pixels (4 corners) ──solvePnP──► position in CAMERA frame ──extrinsics──► position in ROBOT BASE frame
                                   (x right, y down, z forward)              (X forward, Y left, Z up, mm)
```

### Box 4: Scene (`vision/scene.py`)
Sorts everything the camera sees into two lists:
- **targets**: QR codes the registry says `PICK`, with 3-D position. Tracked over frames: smoothed, and
  "confirmed" after 5 hits in a row.
- **obstacles**: YOLO/colour objects without a pickable QR, plus QR codes marked `IGNORE` or unknown. Each
  gets a **zone** (`LEFT` / `CENTER` / `RIGHT`) and a **near** flag (bottom of the box low in the image =
  close to the robot).

### Box 5: Decision (`decision/`)
- `engine.py`: one rule. Look up the QR id in the registry and return `PICK`, `IGNORE` or `NO_ACTION`.
- `navigation.py` (**Wanderer**): drives around when there's no target. Obstacle ahead (ultrasonic < 30 cm,
  or camera obstacle in the centre and near) → turn toward the side with more room. Every 12 s it spins in place
  to look around.
- `mission.py`: the **state machine**, the "plan" of the robot:

```
            confirmed PICK cube seen                 cube in reach window,
 ┌─────────┐ ─────────────────────────► ┌──────────┐ steady, IK ok           ┌─────────┐
 │ EXPLORE │                            │ APPROACH │ ──────────────────────► │ PICKING │
 │ wander, │ ◄───────────────────────── │ align,   │                         │ arm     │
 │ avoid   │   cube lost / unreachable  │ drive    │                         │ sequence│
 └─────────┘   / path blocked 3 s       │ closer   │                         └────┬────┘
      ▲                                 └──────────┘                              │
      └───────────────────────── arm sequence done (cube remembered) ─────────────┘
```

In APPROACH the robot first **turns** until the cube is within ±20° (`ALIGN_*`), then **drives** slowly with
steering until the cube is 120–230 mm away (the arm's reach window), then **holds still** until the position is
stable.

### Box 6: Kinematics (`kinematics/arm_ik.py`)
Turns "the cube is at (x, y, z) mm" into "set the 6 servos to these angles". This is **inverse kinematics (IK)**.
- **Base** angle = `atan2(y, x)`: rotate the arm to face the cube.
- In the vertical plane, shoulder + elbow are a **2-link arm**, solved with the law of cosines so the wrist
  lands in the right spot.
- The **wrist pitch** makes the gripper point straight down (−90°). If that's out of reach, flatter angles are
  tried.
- The **wrist roll** turns the jaws to match the cube's rotation.
- Each joint angle becomes a servo angle with `servo = zero + direction × joint`, checked against min/max.

It returns an 8-step **pick sequence**:
`open → pregrasp (hover 60 mm above) → grasp → close → lift → deposit (over the bin) → release → home`.

`forward()` does the opposite (angles → position), which the tests use to check that IK is correct.

### Box 7: Communication (`communication/`)
- `serial_client.py` (**SerialLink**): opens the USB port. A **background thread** reads every line from the
  ESP32: `SENS` lines update the latest sensor values, and other lines go into a queue so the code can wait for
  `DONE ARM`.
- `robot.py`:
  - `drive(l, r)` sends `DRIVE` and **resends it every 0.2 s**, because the ESP32 stops the wheels if it hears
    nothing for 0.6 s.
  - `run_sequence(steps)` runs the 8 arm steps **in a background thread** (send `ARM ...`, wait for
    `DONE ARM`, next step), so the camera loop keeps running while the arm moves.

### Box 8: Firmware (`firmware/esp32_controller/esp32_controller.ino`)
The only code on the ESP32. Its `loop()` runs thousands of times per second and does 4 small jobs, none of which
ever waits long:

```cpp
void loop() {
  readSerial();        // collect characters; on '\n' run handleLine(): PING / DRIVE / STOP / ARM / HOME
  updateUltrasonic();  // ping ONE sensor every 30 ms (round robin); send "SENS f l r b" every 100 ms
  safetyChecks();      // watchdog (no DRIVE for 600 ms → stop) + stop if < 12 cm in the driving direction
  updateServos();      // move each servo a small step toward its target (60 deg/s); "DONE ARM" when there
}
```

Things to learn from it:
- **Non-blocking design.** Nothing uses `delay()` for long. Servos move a little each pass instead of jumping,
  so the robot can read sensors and answer commands while the arm is moving.
- **Smooth servo motion**: a speed limit of 60°/s protects the gears and keeps the cube from flying out of
  the gripper.
- **Safety in hardware, not just software:** the wheels won't move while the arm moves, servo angles are clamped
  to `SERVO_MIN/MAX`, and the 12 cm reflex stop works even if the laptop crashes.
- **PWM**: motors get a 20 kHz PWM signal for speed plus two direction pins. Servos get a standard 50 Hz
  servo pulse (500–2400 µs).
- **Ultrasonic**: send a 10 µs pulse on TRIG, measure how long ECHO stays high; `cm = µs / 58`.

---

## 5. Walk-through: one cube, from camera to gripper (full mode)

```
 1. main.py         grabs a frame from the webcam
 2. qr_detector     finds "ITEM_001" with 4 corners at pixels (602,410) (668,409) (670,475) (601,476)
 3. engine          registry says ITEM_001 → PICK
 4. pose            solvePnP + extrinsics → cube centre at x=+610, y=+150, z=+25 mm (in front, a bit left)
 5. scene           5th frame in a row → CONFIRMED
 6. mission         EXPLORE → APPROACH. Bearing +14° (< 20°) → APPROACH_FORWARD with steering
 7. robot           "DRIVE 62 118"  ──USB──►  ESP32 sets left/right PWM; wheels turn, robot curves left
                    (resent every 0.2 s; ESP32 keeps sending "SENS ..." back)
 8. ...             frames later: cube at x=+205, y=-4 → inside 120–230 mm → HOLD until steady
 9. arm_ik          base -1.1°, shoulder..., wrist straight down → 8 servo poses
10. robot thread    "ARM 89 39 42 9 91 90" ──► ESP32 moves servos smoothly ──► "DONE ARM"
                    ... repeated for pregrasp, grasp, close, lift, deposit, release, home
11. mission         PICKING → EXPLORE, ITEM_001 remembered as collected (never picked twice)
```

---

## 6. Where to start reading the code

Read in this order; each file is short:

1. `config/settings.py`: all the numbers and the coordinate system (comments at the top).
2. `main.py`: the main loop; see how the boxes are connected.
3. `decision/mission.py`: the state machine (the "story" of the robot).
4. `vision/scene.py` → `vision/pose.py`: how pixels become millimetres.
5. `kinematics/arm_ik.py`: how millimetres become servo angles.
6. `communication/robot.py` → `serial_client.py`: how commands leave the laptop.
7. `firmware/esp32_controller/esp32_controller.ino`: what happens on the other end of the cable.

**Hands-on exercises**
- Run `python -m tests.test_geometry` and read the test that checks IK against forward kinematics.
- Open the ESP32 by hand: `python -m serial.tools.miniterm /dev/cu.usbserial-XXXX 115200`, type `PING`,
  `HOME`, `DRIVE 80 80` (wheels stop by themselves after 0.6 s: that's the watchdog), `STOP`.
- In virtual mode, change `CAMERA_PITCH_DEG` in settings and watch how far ahead the robot can see.
- Add `ITEM_004` to `object_registry.json` and print its label with `python -m tools.make_qr_labels ITEM_004`.

---

## 7. Glossary

| Term | Meaning |
|---|---|
| **Firmware** | The program stored in the microcontroller's flash memory; runs on power-up |
| **Flash / upload** | Compile the `.ino` and write it into the ESP32 |
| **Serial / UART** | Sending bytes one after another over a wire; here over USB at 115200 bits/s |
| **Baud rate** | Serial speed; both sides must use the same value (115200) |
| **PWM** | Switching a pin on/off very fast; the on-time fraction sets motor speed or servo angle |
| **Watchdog** | A timer that stops the robot if commands stop arriving |
| **solvePnP** | OpenCV function that finds an object's 3-D pose from known points and their pixels |
| **Intrinsics** | Camera lens properties (focal length, centre); from `tools/calibrate_camera.py` |
| **Extrinsics** | Where the camera is mounted on the robot (position + tilt) |
| **Inverse kinematics (IK)** | Computing joint angles that put the gripper at a wanted position |
| **Forward kinematics (FK)** | Computing the gripper position from joint angles |
| **State machine** | A program that is always in one named state (EXPLORE / APPROACH / PICKING) and switches on events |
| **YOLO** | "You Only Look Once", a fast neural network for object detection |
| **Registry** | `object_registry.json`, the list of known QR ids and what to do with each |

"""
Central configuration for the QR-cube picking robot.

Coordinate convention used everywhere (the "robot/arm base frame"):
    origin = floor point directly under the arm's base rotation axis
    +X     = forward (driving direction)
    +Y     = left
    +Z     = up
    units  = millimetres, angles in degrees

Every value marked MEASURE must be measured on the real robot. Every value
marked CALIBRATE must be checked with the arm powered from a supply that has a
physical cutoff, moving slowly, before running the full mission.
"""

# --------------------------------------------------------------------------
# Run mode
# --------------------------------------------------------------------------
# "test": webcam only. No serial port. Detections, decisions, coordinates and
#         the exact commands that WOULD be sent are printed in the terminal.
# "full": talks to the ESP32 over USB serial. Reads the 4 ultrasonic sensors,
#         drives the base and moves the 6-servo arm.
# The --mode command-line flag overrides this.
MODE = "test"

# --------------------------------------------------------------------------
# Camera
# --------------------------------------------------------------------------
CAMERA_INDEX = 0
FRAME_WIDTH = 1280
FRAME_HEIGHT = 720

# Written by tools/calibrate_camera.py. When missing, intrinsics are
# approximated from CAMERA_HFOV_DEG (less accurate: ~5-10 % distance error).
CAMERA_CALIBRATION_FILE = "config/camera_calibration.json"
CAMERA_HFOV_DEG = 70.0          # Horizontal field of view of the webcam (datasheet)

# Camera pose relative to the arm base frame.                         MEASURE
CAMERA_POSITION_MM = (-20.0, 0.0, 260.0)  # (x forward, y left, z up) of the lens
CAMERA_PITCH_DEG = 40.0                   # tilt DOWN from horizontal (+ = looking down)
# The camera must see the whole reach window (REACH_MIN_MM..REACH_MAX_MM) on the
# floor, or the cube disappears before the arm can grab it. main.py prints the
# visible floor range at start-up and warns if it does not cover the window.
CAMERA_YAW_DEG = 0.0                      # rotation left (+) / right (-)

# --------------------------------------------------------------------------
# Objects
# --------------------------------------------------------------------------
MODEL_PATH = "yolo26n.pt"
CONFIDENCE = 0.45
USE_YOLO = False                # False = QR-only + front ultrasonic obstacle avoidance (fast, no false positives)

# Default physical sizes; object_registry.json can override per item.  MEASURE
QR_SIZE_MM = 40.0               # side length of the printed black QR square
CUBE_SIZE_MM = 50.0             # cube edge length

# A QR must be seen this many consecutive frames before it is trusted.
CONFIRM_FRAMES = 5
# Forget a target that has not been seen for this long.
TARGET_LOST_TIMEOUT_S = 2.5
# While approaching, keep the last motion this long when the QR is not decoded.
COAST_S = 0.4
# Smoothing of target position (0..1, higher = follow new measurements faster).
POSITION_SMOOTHING = 0.4
# Position must stay within this many mm over the confirm window before picking.
PICK_STABILITY_MM = 15.0

# YOLO boxes that do not contain a pickable QR are treated as obstacles.
# A box is "near" when its bottom edge is below this fraction of the image height.
VISION_OBSTACLE_NEAR_FRAC = 0.70
# Centre corridor (fraction of image width) the robot will drive through.
VISION_CORRIDOR_FRAC = 0.40
# COCO classes never treated as obstacles (e.g. the table the robot is on).
VISION_IGNORE_CLASSES = {"dining table"}

# --------------------------------------------------------------------------
# Navigation (4 ultrasonic sensors: front, left, right, back), centimetres
# --------------------------------------------------------------------------
US_STOP_CM = 30.0               # obstacle ahead closer than this -> turn away
US_SIDE_MIN_CM = 15.0           # too close to a side -> veer away
US_BACK_MIN_CM = 20.0           # minimum free space to reverse
US_APPROACH_MIN_CM = 10.0       # while approaching a cube, stop only below this
APPROACH_BLOCKED_S = 3.0        # blocked that long while approaching -> skip the cube for 30 s
US_MAX_VALID_CM = 400.0         # readings above / no echo = "far"

# Motor speed commands, range -255..255
SPEED_CRUISE = 150
SPEED_SLOW = 90
SPEED_TURN = 120
SPEED_ALIGN = 80

# When exploring, rotate in place periodically to look for cubes.
EXPLORE_SCAN_EVERY_S = 12.0
EXPLORE_SCAN_DURATION_S = 2.5

# Approach: the robot stops when the cube is inside this window (arm base frame).
REACH_MIN_MM = 120.0            # closer than this -> back up
REACH_MAX_MM = 230.0            # farther than this -> drive closer
ALIGN_TOLERANCE_DEG = 20.0      # |bearing| above this -> rotate in place first
STEER_GAIN = 2.0                # differential speed per degree of bearing

# --------------------------------------------------------------------------
# 6-servo arm geometry                                                MEASURE
# Joints: 0 base yaw, 1 shoulder pitch, 2 elbow pitch, 3 wrist pitch,
#         4 wrist roll, 5 gripper
# --------------------------------------------------------------------------
ARM_SHOULDER_HEIGHT_MM = 95.0   # shoulder axis height above the floor
ARM_SHOULDER_OFFSET_MM = 0.0    # shoulder axis forward of the base axis
ARM_UPPER_LEN_MM = 105.0        # shoulder axis -> elbow axis
ARM_FORE_LEN_MM = 100.0         # elbow axis -> wrist-pitch axis
ARM_TOOL_LEN_MM = 120.0         # wrist-pitch axis -> centre between closed fingertips

# Grasp approach. -90 = straight down from above. If the cube is not reachable
# from above, flatter approach angles are tried down to APPROACH_ANGLE_MIN_DEG.
APPROACH_ANGLE_DEG = -90.0
APPROACH_ANGLE_MIN_DEG = -20.0
GRASP_Z_OFFSET_MM = 0.0         # + grabs higher on the cube
PREGRASP_LIFT_MM = 60.0         # hover height above the grasp point
LIFT_AFTER_GRASP_MM = 80.0

# Joint angle -> servo angle mapping.                                 CALIBRATE
# servo_deg = zero + direction * joint_deg, then checked against [min, max].
# Joint angle 0 means:
#   base        : arm points straight forward (+X)
#   shoulder    : upper arm horizontal, pointing forward
#   elbow       : forearm in line with upper arm (arm straight)
#   wrist_pitch : tool in line with forearm
#   wrist_roll  : gripper jaws open/close along the robot's left-right axis
# Positive joint angles: base turns left, shoulder/elbow/wrist rotate up.
SERVO_CONFIG = {
    "base":        {"channel": 0, "zero": 90.0, "direction": 1,  "min": 0.0,  "max": 180.0},
    "shoulder":    {"channel": 1, "zero": 0.0,  "direction": 1,  "min": 10.0, "max": 170.0},
    "elbow":       {"channel": 2, "zero": 90.0, "direction": 1,  "min": 0.0,  "max": 180.0},
    "wrist_pitch": {"channel": 3, "zero": 90.0, "direction": 1,  "min": 0.0,  "max": 180.0},
    "wrist_roll":  {"channel": 4, "zero": 90.0, "direction": 1,  "min": 0.0,  "max": 180.0},
    "gripper":     {"channel": 5, "zero": 0.0,  "direction": 1,  "min": 10.0, "max": 100.0},
}
JOINT_ORDER = ["base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper"]

GRIPPER_OPEN_DEG = 90.0         # servo angle, jaws open wider than the cube   CALIBRATE
GRIPPER_CLOSED_DEG = 35.0       # servo angle, holding the cube firmly         CALIBRATE

# Fixed servo poses (servo degrees, JOINT_ORDER).                     CALIBRATE
POSE_HOME = [90, 120, 30, 60, 90, 90]       # folded, gripper open, camera view clear
POSE_DEPOSIT = [180, 110, 60, 60, 90, 35]   # above the on-board bin, still closed

# --------------------------------------------------------------------------
# Wi-Fi / Serial link to the ESP32 (full mode)
# --------------------------------------------------------------------------
ESP32_HOST = "192.168.4.1"      # Wi-Fi IP of ESP32 (AP default = 192.168.4.1); set None to use USB serial
ESP32_TCP_PORT = 8888
SERIAL_PORT = "auto"            # used if --port is given or ESP32_HOST is None
BAUD_RATE = 115200
SERIAL_TIMEOUT = 0.1
ARM_MOVE_TIMEOUT_S = 8.0        # max wait for "DONE ARM" per arm move
SENSOR_STALE_S = 1.5            # sensor data older than this -> stop driving
DRIVE_RESEND_S = 0.2            # resend drive commands (firmware watchdog = 0.6 s)

# --------------------------------------------------------------------------
# Test mode
# --------------------------------------------------------------------------
SIM_ARM_STEP_S = 0.4            # simulated duration of each arm move
SIM_SENSORS_CM = None           # None = sensors unknown (treated as clear),
                                # or a dict e.g. {"front": 25, "left": 80, "right": 40, "back": 100}
PRINT_INTERVAL_S = 0.5          # throttle for repeated detection lines
TEST_FORGET_COLLECTED_S = 8.0   # test mode: the same cube can be "picked" again after this
SHOW_WINDOW = True              # OpenCV preview window (--headless disables)

# --------------------------------------------------------------------------
# Virtual mode (python main.py --virtual)
# --------------------------------------------------------------------------
VIRTUAL_ARENA_MM = 3000.0       # square room side
VIRTUAL_OBSTACLES = 8           # boxes, bins, buckets, crates, pillars, shelves
VIRTUAL_EXTRA_PICK_CUBES = 5    # simulated PICK cubes on top of object_registry.json
VIRTUAL_EXTRA_IGNORE_CUBES = 2  # simulated IGNORE cubes (treated as obstacles)

"""SmartBoat configuration. Edit this file; nothing else needs changing for a first run."""

# ---------------- Serial links ----------------
ESP_PORT = "/dev/ttyUSB0"      # ESP32 over USB (try /dev/ttyACM0 if this fails)
ESP_BAUD = 115200
GPS_PORT = "/dev/serial0"      # NEO-6M on the Pi's GPIO UART (or /dev/ttyUSB1 for a USB GPS)
GPS_BAUD = 9600

# ---------------- Camera + detection ----------------
CAMERA_TYPE = "picamera"      # "picamera" = ribbon-cable Pi Camera Module, "usb" = USB webcam
CAM_INDEX = 0                  # only used for USB webcams
FRAME_W, FRAME_H = 320, 240    # keep small: the Pi 3 only has 1 GB RAM
DETECT_BACKEND = "tflite"      # "tflite" = real AI model, "color" = tabletop test with coloured paper
MODEL_PATH = "models/detect.tflite"
LABELS_PATH = "models/labelmap.txt"
MIN_CONF = 0.5
OUTPUT_ORDER = (0, 1, 2)       # tensor positions of (boxes, classes, scores) in the model output

# Map model labels -> the three categories the boat cares about.
# The stock COCO model has NO "plastic" class, so bottle/cup act as stand-ins.
# For real floating debris, train a custom model and add its labels here.
CLASS_MAP = {
    "person": "human",
    "boat": "boat",
    "bottle": "plastic",
    "cup": "plastic",
    "plastic": "plastic",      # used by a custom-trained model
}

# ---------------- Autonomous behaviour ----------------
STEER_DEADBAND = 0.12          # plastic centred within +/-12% of the frame -> drive straight at it
BOAT_AVOID_AREA = 0.06         # another boat covering >6% of the frame -> steer away
PATROL_FWD_S = 3.0             # search pattern: go forward this long...
PATROL_TURN_S = 1.2            # ...then turn this long
HUMAN_HOLD_S = 2.0             # keep the human alert up this long after the last sighting

# ---------------- Trash bin ----------------
BIN_FULL_PCT = 90
BIN_CLEAR_PCT = 70             # hysteresis: alert clears only after the bin is emptied below this

# ---------------- GPS / safety ----------------
GEOFENCE_M = 150               # farther than this from home -> alert (and return home in autonomous)
HOME_RADIUS_M = 5              # "arrived home" distance
RETURN_HOME_WHEN_FULL = True
MOVING_SPEED_MS = 0.5          # GPS course is only trustworthy above this speed

# ---------------- Dashboard ----------------
HOST = "0.0.0.0"
PORT = 5000
DEFAULT_SPEED = 200            # 0-255

# ---------------- Optional Telegram push for "bin full" etc. ----------------
TELEGRAM_TOKEN = ""            # from @BotFather; leave empty to disable
TELEGRAM_CHAT_ID = ""

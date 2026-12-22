"""
go2_gesture.py - drive the Unitree Go2 with hand gestures seen by its camera (or a local one),
with the same safety MODES and action table as go2_keyboard.py / action_menu.py.

The dog's front camera (default) or a local camera (CAMERA_SOURCE) feeds MediaPipe Hand Landmarker,
which tracks up to two hands, and a held gesture is sent as a virtual remote press on
rt/wirelesscontroller (or via the light API), exactly like the action menu.

Gestures: every detectable gesture is listed in GESTURES (master block); uncomment a row
and give it an action label from ACTIONS (the reference table below the master block).
  two hands: X (index fingers or wrists crossed), prayer (palms together, fingers up),
             heart, both_palm_up (open hands, palms toward the dog, fingers down or forward),
             both_point_out / both_point_in (index fingers sideways, pointing away from /
             toward each other), and both_<shape> when both hands show the same shape
             (e.g. both_point_left = both hands point to the DOG's left).
  Left/right are always from the DOG's point of view (as its camera sees you), so the
  dog's left is your right.
  See gesture_sheet.html for a picture of each gesture.
  one hand : high_five, palm_up, fist, point_up, point_down, point_left, point_right, victory, rock, call,
             ok, thumb_up, thumb_down   (used only when exactly one hand shows a shape)
Default mapping: X -> Soft emergency stop (ESTOP_HOLD_S, ignores busy/cooldown),
both_point_down -> Sit Down, both_point_up -> Reset / Stand up from a fall,
heart -> Love, both_fist -> Greet, both_palm_up -> Shake Hands,
both_victory -> Dance, both_point_left / both_point_right -> Turn left / right in place
(Dance and the turns are move-class: sent only in move mode, no extra key press).
high_five = open hand, fingers up; palm_up = open hand, fingers down or forward.
Mapped or not, every detected gesture is shown in the window and counted.

Modes (as in the action menu, go2_keyboard.py)
  stationary : moves IN PLACE (no walking/jumping), plus everything in freeze.
  move       : walking, jumping, dancing, turns. Move-class gestures are sent
               directly (both hands are busy).
  risky      : flips, roll over, handstand, two-leg moves. Chosen like the other modes
               (key m, then y) when ALLOW_RISKY = True. Padded, clear area only.
  freeze     : NO body motion. Only light, obstacle avoidance and buzzer.
  The start mode is approved in the terminal by typing 'yes'.
  Actions not allowed in the current mode are shown as "blocked" and not sent.

Keys (video window must be focused; keys send even in DRY_RUN)
  0 = DAMPING (L2+B, soft e-stop)   1 = Reset / Stand up from a fall (L2+X)
  2 = Sit Down (R1+B; blocked in freeze mode)
  m = pick next mode, then y to approve   c = next camera (CAMERA_SOURCES)   q / Esc = quit

Video window: hand skeletons, "Hands: n/2", mode, per-hand shape and index angle,
hold bar, detected gesture -> action in large text, tally per gesture, status, FPS.

Safety: clear area, nobody near the dog, physical remote in hand (L2+B = soft stop).
Unitree app closed (only one WebRTC client at a time). DRY_RUN = True sends no gestures.

ACTIONS lists every action we know of (same table as go2_keyboard.py). Rows that
are commented out have NOT been tested on our Go2 Air (firmware V1.1.11).
Not yet tested on our Go2 Air (update after testing on a padded, clear area):
  move   : walking/running/stair/endurance modes; the in-place turns (mapped by
           default, active, but not yet tried on the dog); all Sport API gaits
  stationary (API): Balance stand, Stand up, Rise from sit, Content, Scrape,
           Wiggle hips, Dance 2
  risky  : Roll over (Wallow), front, left, right and back flip, Handstand, Walk upright, Stand out, Free jump
  freeze : Avoidance on/off, Buzzer
Sport API numbers depend on the dog's motion mode ("normal" / "mcf"), read once
at start with the read-only motion_switcher CheckMode request (api 1001).

Requires: pip install unitree_webrtc_connect mediapipe opencv-python
Run:      python3 go2_gesture.py

Strip (2.10.0): a column on the video shows [gesture photo | action render] for every
GESTURES row the CURRENT mode allows (built from GESTURES, so new rows appear by
themselves). Rows share the full height; the strip never exceeds STRIP_MAX_FRAC of
the width. The row being held lights up green. Key STRIP_KEY (g) shows/hides it.

v2.11.0: c switches the camera live (CAMERA_SOURCES: dog/twin camera, laptop camera, other cameras).

Author: Emma L. D. Lieker, 2026-12-09 (2.9.4: 2026-12-11; 2.9.5, 2.9.6, 2.10.0: 2026-12-17; 2.11.0: 2026-12-18; 2.11.1-2.12.1: 2026-12-19; 2.12.2: 2026-12-22; 2.12.3: 2026-12-22), Version 2.12.3
"""

# =============================================================================
# MASTER VALUES  (edit only this block; the ACTIONS reference table follows below it)
# =============================================================================
CONN_METHOD    = "LocalSTA"     # "LocalSTA" (home Wi-Fi) or "LocalAP"
ROBOT_IP       = None           # None = auto-discover; or "192.168.x.y"
SERIAL_NUMBER  = None           # optional, if several robots are on the network
DISCOVERY_S    = 3
CAMERA_SOURCE  = "dog"          # "dog" = the dog's front camera; 0 = laptop camera; 1, 2... = other cameras
CAMERA_SOURCES = ["dog", 0, 1]  # window key CAMERA_KEY cycles through these while running ("dog" needs ROBOT_CONNECT)
CAMERA_KEY     = "c"
ROBOT_CONNECT  = True           # False = test gestures with a local camera, no robot (nothing is sent)

DRY_RUN        = False          # True = detect + display only; gestures send nothing (keys still send)
DEFAULT_MODE   = "stationary" # "stationary" | "move" | "risky" | "freeze"
ALLOW_RISKY    = True           # True = key m cycles stationary -> move -> risky -> freeze; False = risky never selectable
CHECK_MOTION_MODE  = True       # read the motion mode once at start (read-only, api 1001)
MOTION_MODE_FALLBACK = "normal" # used if the read fails: "normal" | "mcf"
CONFIRM_WINDOW_S = 5.0          # time to press y after m (mode changes)

MIN_DETECTION_CONF = 0.6        # MediaPipe defaults are 0.5
MIN_PRESENCE_CONF  = 0.5
MIN_TRACKING_CONF  = 0.5
ANGLE_TOL_DEG  = 35             # max tilt from vertical for up/down (else "side")
MIN_EXTENSION  = 0.6            # index knuckle->tip length / palm length (wrist->middle knuckle)
REQUIRE_OTHERS_CURLED = True    # pointing only if middle, ring, pinky are folded
OK_PINCH       = 0.35           # "ok": thumb tip-index tip distance / palm length
HEART_TOUCH    = 0.5            # "heart": both index tips and both thumb tips this close (/ palm)
X_WRIST_TOUCH  = 0.6            # "X" (wrists crossed): wrists this close (/ palm)
X_MIN_ANGLE    = 50             # "X": min angle between the two hands/fingers (deg)
PRAYER_TOUCH   = 0.5            # "prayer": knuckles and middle fingertips this close (/ palm)
ESTOP_HOLD_S   = 0.3            # hold time for gestures mapped to ESTOP_ACTION (shorter)
ESTOP_GESTURE_IN_DRY_RUN = True # gesture-triggered emergency stop is sent even in DRY_RUN
HOLD_S         = 0.8            # gesture must be held this long
DROPOUT_S      = 0.2            # a gesture missing from detection this long or less does not reset its hold
COOLDOWN_S     = 0.5            # safety margin after an action has finished (measured, see MEASURED_FINISH_S)
# MEASURED_FINISH_S: seconds from the START of the press until the dog has finished
# (last body motion), max of 2 recordings per action on the Go2 Air, 2026-12-03
# (unitree-go2air-digital-twin/data/actions, 20 Hz sportmodestate). They replace
# duration_s in ACTIONS: duration_s = finish - (PRESS_S + NEUTRAL_TAIL_S), i.e. counted
# from the end of sending. Actions not listed keep the duration_s in ACTIONS (fallback).
MEASURED_FINISH_S = {
    "Sit Down":                     1.2,
    "Reset / Stand up from a fall": 1.2,
    "Soft emergency stop":          1.5,
    # "Locking Posture / prone":      0.3,   # barely moves on the Air  # REMOVED 2026-12-11: no visible effect on our Go2 Air
    "Stretch":                      3.9,
    "Shake Hands":                  4.5,
    "Love":                         5.9,
    "Greet":                        6.7,
    "Pounce":                       3.9,
    "Jump Forward":                 4.9,
    "Dance":                       16.5,   # 2026-12-18 20 s recording (old 12 s takes were cut)
    "Wallow / roll over (API)":     5.5,
    "Front flip":                   3.8,   # 2026-12-18 takes 1+2: 3.78 / 3.79 s
    "Wiggle hips (API)":            5.8,
}
SKIP_IF_SAME   = False          # True = block repeating the last action; False = same gesture may fire again after the hands change + cooldown

INFER_WIDTH    = 640            # frames are downscaled to this width for MediaPipe
PROCESS_HZ     = 15             # max MediaPipe runs per second
WINDOW_SCALE   = 1.0            # video window size factor

# Gesture -> action strip over the video (only the mappings the current mode allows)
SHOW_STRIP     = True           # strip visible at start
STRIP_KEY      = "g"            # window key: show/hide the strip
STRIP_SIDE     = "left"        # "right" | "left"
STRIP_MAX_FRAC = 0.20           # strip is never wider than this fraction of the video width
STRIP_ALPHA    = 0.85           # darkening of the video behind the strip (0 = none, 1 = black)
STRIP_LABELS   = False          # True = action name under each row
STRIP_HILITE   = True           # green frame + hold bar on the row whose gesture is held
# Image search folders (relative = next to this script), first hit wins. Files are found by
# name: gesture key -> "<key>.png"; action label -> lower case, non-letters as "_" ("Sit Down" -> sit_down.png).
STRIP_GESTURE_DIRS = ["docs/strip/gestures", "../gesture_photos"]
STRIP_ACTION_DIRS  = ["docs/strip/actions", "../action_photos/low_res"]
STRIP_IMAGE_ALIASES = {         # only where the file name differs from the rule above
    "X":                            "X_fingers",
    "Reset / Stand up from a fall": "stand",
    "Soft emergency stop":          "damping",
    "Turn left in place":           "turn_left",
    "Turn right in place":          "turn_right",
    "Wiggle hips (API)":            "wiggle_hips",
    "Wallow / roll over (API)":     "roll_over",
}

# GESTURES: gesture -> action label from ACTIONS (below). This lists EVERY detectable
# gesture: uncomment a row and add an action label to use it. Commented = not mapped.
# Mapped or not, every detected gesture is shown in the window and counted.
GESTURES = {
    # --- two hands -------------------------------------------------------------
    "X":               "Soft emergency stop",           # index fingers or wrists crossed
    "both_point_down": "Sit Down",
    "both_point_up":   "Reset / Stand up from a fall",
    "heart":           "Love",                          # index tips touch above thumb tips
    "both_ok":         "Stretch",                            # thumb-index ring on both hands
    "both_palm_up":    "Shake Hands",                   # open hands, palms to the dog, fingers down
    "both_high_five":   "Pounce",                              # open hands, fingers up
    "both_fist":       "Greet",                         # both hands closed
    "both_point_left": "Turn left in place",            # both point to the DOG's left
    "both_point_right": "Turn right in place",          # both point to the DOG's right
    # "both_point_out":  "",                            # sideways, away from each other
    # "both_point_in":   "",                            # sideways, toward each other
    "both_victory":    "Dance",                         # V sign with both hands (move mode)
    "both_rock":       "Wiggle hips (API)",             # index + pinky (stationary, untested)
    "both_call":       "Front flip",                    # thumb + pinky (RISKY, untested)
    # "prayer":          "",                            # palms together, fingers up
    # "both_thumb_up":   "",
    "both_thumb_down": "Wallow / roll over (API)",      # RISKY, untested
    # --- one hand (only when exactly one hand shows a shape) ---------------------
    # "high_five":       "",                            # open hand, fingers up
    # "palm_up":         "",                            # open hand, fingers down or forward
    # "fist":            "",
    # "point_up":        "",
    # "point_down":      "",
    # "point_left":      "",
    # "point_right":     "",
    # "victory":         "",
    # "rock":            "",
    # "call":            "",
    # "ok":              "",
    # "thumb_up":        "",
    # "thumb_down":      "",
}
ESTOP_KEY      = "0"            # window key -> ESTOP_ACTION (works in every mode, even DRY_RUN)
ESTOP_ACTION   = "Soft emergency stop"
RESET_KEY      = "1"            # window key -> RESET_ACTION
RESET_ACTION   = "Reset / Stand up from a fall"
SIT_KEY        = "2"            # window key -> SIT_ACTION (only where the mode allows it)
SIT_ACTION     = "Sit Down"

PRESS_S        = 0.5            # normal press duration
LONG_PRESS_S   = 3.5            # for "long press" actions
TAP_S          = 0.15           # duration of each tap in multi-tap actions
TAP_GAP_S      = 0.25           # pause between taps
SEND_HZ        = 20             # frames per second (real remote ~20 Hz)
NEUTRAL_LEAD_S = 0.3            # neutral frames before an action
NEUTRAL_TAIL_S = 0.5            # neutral frames after an action
LIGHT_ON_LEVEL = 10             # 0..10 for the light-API actions
TURN_YAW_RATE  = 0.8            # rad/s for the in-place turns (0.8 -> ~7.9 s for 360 deg); max 1.5
TURN_DEG       = 360            # how far one turn action rotates the dog
TURN_USE_IMU   = True           # stop when the dog's IMU yaw has turned TURN_DEG; False = timed only
TURN_TIMEOUT_X = 1.5            # IMU mode: give up after this x the nominal turn time
TURN_SEND_HZ   = 10             # Move commands per second while turning
CAMERA_MIRRORED = False         # the dog's camera is not mirrored (affects left/right, both_palm_up)
LOG_DIR        = "logs"         # relative = next to this script
# =============================================================================


# =============================================================================
# ACTIONS - every action the robot offers via the remote (from the action menu).
# Reference table: map these labels to gestures in GESTURES above.
#   (label, buttons, mode class, how, duration_s)
#   buttons    : names from KEYS_BITMAP ([] for API actions)
#   class      : "always" | "stationary" | "move" | "risky" | "freeze"
#   how        : "press" | "long" | "taps:N" | "light:LEVEL" | "turn:+1" (left) / "turn:-1" (right)
#                | "api:<SPORT_ID name>"
#   Commented-out rows: NOT yet tested on our Go2 Air. Un-comment after testing.
#   duration_s : how long the dog needs to FINISH the action after the press ends
# =============================================================================
ACTIONS = [
    # --- always available -------------------------------------------------------
    ("Soft emergency stop",            ["L2", "B"],        "always",     "press",  2.0),  # Damping
    ("Reset / Stand up from a fall",   ["L2", "X"],        "always",     "press",  1.5),
    # --- stationary: moves in place ---------------------------------------------
    ("Sit Down",                       ["R1", "B"],        "stationary", "press",  1.0),
    ("Stretch",                        ["R2", "A"],        "stationary", "press",  4.0),
    ("Shake Hands",                    ["R2", "B"],        "stationary", "press",  4.0),
    ("Greet",                          ["L1", "A"],        "stationary", "press",  7.0),
    ("Love",                           ["R2", "Y"],        "stationary", "press",  5.5),
    # ("Locking Posture / prone",        ["L2", "A"],        "stationary", "press",  1.0),  # tested: no visible effect on our Air (removed 2026-12-11)
    # ("Standing Mode",                ["Select"],         "stationary", "press",  1.5),  # no visible effect (2026-11-27)
    # --- move: the dog can leave its spot ------------------------------------------
    ("Pounce",                         ["R1", "X"],        "move",       "press",  3.0),
    ("Jump Forward",                   ["R1", "A"],        "move",       "press",  3.0),
    ("Dance",                          ["L1", "B"],        "move",       "press", 10.0),
    ("Turn left in place",             [],                 "move",       "turn:+1", TURN_DEG / 57.29578 / TURN_YAW_RATE),  # mapped; UNTESTED on the dog
    ("Turn right in place",            [],                 "move",       "turn:-1", TURN_DEG / 57.29578 / TURN_YAW_RATE),  # mapped; UNTESTED on the dog
    # ("Unlock / Walking Mode",          ["Start"],          "move",       "press",  1.0),
    # ("Keep Walking Mode (double tap)", ["Start"],          "move",       "taps:2", 1.0),
    # ("Running Mode",                   ["L2", "Start"],    "move",       "press",  1.0),
    # ("Stair Climbing Mode 1",          ["Right", "Start"], "move",       "press",  1.0),
    # ("Stair Climbing Mode 2",          ["Left", "Start"],  "move",       "press",  1.0),
    # ("Endurance Mode",                 ["L1", "Select"],   "move",       "press",  1.0),
    # ("Economic gait (API)",            [],                 "move",       "api:EconomicGait", 1.0),
    # ("Free walk (API)",                [],                 "move",       "api:FreeWalk",     1.0),
    # ("Cross step (API)",               [],                 "move",       "api:CrossStep",    5.0),
    # ("Moon walk (API, normal)",        [],                 "move",       "api:MoonWalk",     5.0),
    # ("Bound gait (API)",               [],                 "move",       "api:Bound",        5.0),
    # --- stationary, Sport API (NOT yet tested) ------------------------------------
    # ("Balance stand (API)",            [],                 "stationary", "api:BalanceStand", 1.5),
    # ("Stand up (API)",                 [],                 "stationary", "api:StandUp",      1.5),
    # ("Rise from sit (API)",            [],                 "stationary", "api:RiseSit",      1.5),
    # ("Content (API)",                  [],                 "stationary", "api:Content",      5.0),
    # ("Scrape (API)",                   [],                 "stationary", "api:Scrape",       5.0),
    ("Wiggle hips (API)",              [],                 "stationary", "api:WiggleHips",   5.0),
    # ("Dance 2 (API)",                  [],                 "stationary", "api:Dance2",      15.0),
    # --- risky: ALLOW_RISKY + risky mode; padded clear area only (NOT yet tested) -
    ("Wallow / roll over (API)",       [],                 "risky",       "api:Wallow",       5.0),
    ("Front flip",                     [],                 "risky",      "api:FrontFlip",    5.0),
    # ("Left flip",                      [],                 "risky",      "api:LeftFlip",     5.0),
    # ("Right flip (normal only)",       [],                 "risky",      "api:RightFlip",    5.0),
    # ("Back flip",                      [],                 "risky",      "api:BackFlip",     5.0),
    # ("Handstand (Air: reported N/A)",  [],                 "risky",      "api:HandStand",    5.0),
    # ("Walk upright / back stand",      [],                 "risky",      "api:WalkUpright",  5.0),
    # ("Stand out (normal only)",        [],                 "risky",      "api:StandOut",     5.0),
    # ("Free jump (mcf)",                [],                 "risky",      "api:FreeJump",     5.0),
    # --- freeze: no body motion --------------------------------------------------
    ("Head light ON (API)",            [],                 "freeze",     f"light:{LIGHT_ON_LEVEL}", 0.3),
    ("Head light OFF (API)",           [],                 "freeze",     "light:0", 0.3),
    ("Searchlight switch",             ["L2", "Select"],   "freeze",     "press",  0.5),
    # ("Avoidance ON",                   ["X"],              "freeze",     "press",  0.5),
    # ("Avoidance OFF (long press)",     ["Y"],              "freeze",     "long",   0.5),
    # ("Buzzer switch (3 taps)",         ["F1"],             "freeze",     "taps:3", 1.0),
]
# Sport API name -> number in each motion mode (None = not in that mode's list).
# normal = unitree_webrtc_connect SPORT_CMD; mcf = unitree_sdk2 / SPORT_CMD_MCF.
SPORT_ID = {
    "BalanceStand": {"normal": 1002, "mcf": 1002}, "StandUp":      {"normal": 1004, "mcf": 1004},
    "RiseSit":      {"normal": 1010, "mcf": 1010}, "Content":      {"normal": 1020, "mcf": 1020},
    "Wallow":       {"normal": 1021, "mcf": None}, "Dance2":       {"normal": 1023, "mcf": 1023},
    "Scrape":       {"normal": 1029, "mcf": 1029}, "FrontFlip":    {"normal": 1030, "mcf": 1030},
    "WiggleHips":   {"normal": 1033, "mcf": None}, "EconomicGait": {"normal": 1035, "mcf": 1063},
    "StandOut":     {"normal": 1039, "mcf": None}, "LeftFlip":     {"normal": 1042, "mcf": 2041},
    "RightFlip":    {"normal": 1043, "mcf": None}, "BackFlip":     {"normal": 1044, "mcf": 2043},
    "FreeWalk":     {"normal": 1045, "mcf": 2045}, "HandStand":    {"normal": 1301, "mcf": 2044},
    "CrossStep":    {"normal": 1302, "mcf": 2051}, "Bound":        {"normal": 1304, "mcf": 2046},
    "MoonWalk":     {"normal": 1305, "mcf": None}, "FreeJump":     {"normal": None, "mcf": 2047},
    "WalkUpright":  {"normal": None, "mcf": 2050},
}
API_PARAMS     = {"HandStand": {"data": True}, "WalkUpright": {"data": True},
                  "EconomicGait": {"data": True}, "FreeWalk": {"data": True},
                  "CrossStep": {"data": True}, "Bound": {"data": True}, "FreeJump": {"data": True}}
MODE_TEXT = {
    "risky":      "EVERYTHING, including flips, handstand and two-leg moves. Only on a large "
                  "PADDED clear area. Risky gestures are sent WITHOUT a key press.",
    "freeze":     "NO body motion. Only the light, obstacle avoidance and buzzer can be "
                  "sent. The dog will not move its legs or body.",
    "stationary": "Moves IN PLACE only: stand up, sit, stretch, shake hands, greet, love. "
                  "No walking, jumping or dancing. The body and legs WILL move.",
    "move":       "ALL actions enabled, including Pounce, Jump Forward, Dance and walking/"
                  "running modes. The dog can leave its spot. Use only in a large clear "
                  "area. Move gestures are sent WITHOUT a key press.",
}
KEYS_BITMAP    = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F2",
                  "A", "B", "X", "Y", "Up", "Right", "Down", "Left"]  # bits 0..15
MODEL_URL      = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
                  "hand_landmarker/float16/latest/hand_landmarker.task")
# =============================================================================

import os
import re
import sys
import csv
import json
import math
import time
import asyncio
import logging
import threading
import urllib.request
from datetime import datetime

import cv2

_WIN_RECT = os.environ.get("GO2_WIN_RECT")   # demo launcher: "x,y,w,h" (screen points) for this script's window
if _WIN_RECT:   # every frame is letterboxed to the slot, so the window opens at exactly that size (no refit)
    _WX, _WY, _WW, _WH = map(int, _WIN_RECT.split(",")); _WH = max(_WH - 28, 100)   # 28 pt title bar
    _imshow0, _placed = cv2.imshow, set()
    def _imshow_fit(name, img):
        ih, iw = img.shape[:2]; s = min(_WW / iw, _WH / ih)
        img = cv2.resize(img, (max(1, int(iw * s)), max(1, int(ih * s))))
        py, px = _WH - img.shape[0], _WW - img.shape[1]
        _imshow0(name, cv2.copyMakeBorder(img, py // 2, py - py // 2, px // 2, px - px // 2, cv2.BORDER_CONSTANT, value=0))
        if name not in _placed: _placed.add(name); cv2.moveWindow(name, _WX, _WY)
    cv2.imshow = _imshow_fit
import numpy as np
import mediapipe as mp
from mediapipe.tasks.python import BaseOptions, vision
from unitree_webrtc_connect import UnitreeWebRTCConnection, WebRTCConnectionMethod, discover_ip_sn

# ---- Derived values ---------------------------------------------------------
logging.basicConfig(level=logging.FATAL)
_HERE      = os.path.dirname(os.path.abspath(__file__))
_MODEL     = os.path.join(_HERE, os.path.basename(MODEL_URL))
_LOG_DIR   = LOG_DIR if os.path.isabs(LOG_DIR) else os.path.join(_HERE, LOG_DIR)
_LOG_PATH  = os.path.join(_LOG_DIR, f"go2_gesture_{datetime.now():%Y%m%d_%H%M%S}.csv")
_TOPIC_WC  = "rt/wirelesscontroller"
_TOPIC_VUI = "rt/api/vui/request"
_TOPIC_SPORT = "rt/api/sport/request"   # Sport API: Move 1008, StopMove 1003
_TOPIC_STATE = "rt/lf/sportmodestate"   # imu_state.rpy[2] = yaw (rad)
_MODES     = ["freeze", "stationary", "move", "risky"]  # increasing permission
_MODE_CYCLE = [m for m in ("stationary", "move", "risky", "freeze")
               if m != "risky" or ALLOW_RISKY]          # key m, approved with y
_CLASSES   = ["always"] + _MODES
_motion    = {"mode": MOTION_MODE_FALLBACK, "source": "fallback"}
_NEUTRAL   = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}
_DT        = 1.0 / SEND_HZ
_MIN_GAP_S = 1.0 / PROCESS_HZ
_COS_TOL   = math.cos(math.radians(ANGLE_TOL_DEG))
_CONNS     = [(c.start, c.end) for c in vision.HandLandmarksConnections.HAND_CONNECTIONS]
_TIPS, _PIPS = [4, 8, 12, 16, 20], [3, 6, 10, 14, 18]   # thumb, index, middle, ring, pinky
# extended-finger pattern (thumb, index, middle, ring, pinky) -> shape; None = either
_PATTERNS  = [((1, 1, 1, 1, 1), "open"), ((None, 1, 1, 0, 0), "victory"),
              ((None, 1, 0, 0, 1), "rock"), ((1, 0, 0, 0, 1), "call"),
              ((0, 0, 0, 0, 0), "fist")]
_SHAPES    = ["high_five", "palm_up", "fist", "point_up", "point_down", "point_left", "point_right", "victory",
              "rock", "call", "ok", "thumb_up", "thumb_down"]
_ALL_GESTURES = ["X", "prayer", "heart", "both_point_out", "both_point_in"] + [f"both_{x}" for x in _SHAPES] + _SHAPES
_GREEN, _RED, _YEL, _WHITE = (0, 200, 0), (0, 0, 255), (0, 200, 255), (255, 255, 255)


def keys_mask(names):
    return sum(1 << KEYS_BITMAP.index(n) for n in names)


# Measured finish times -> duration_s (counted from the end of sending).
_UNKNOWN = set(MEASURED_FINISH_S) - {r[0] for r in ACTIONS}
if _UNKNOWN:
    sys.exit(f"MEASURED_FINISH_S: labels not in ACTIONS: {sorted(_UNKNOWN)}")
ACTIONS = [r[:-1] + (round(max(0.0, MEASURED_FINISH_S[r[0]] - PRESS_S - NEUTRAL_TAIL_S), 2),)
           if r[0] in MEASURED_FINISH_S else r for r in ACTIONS]

# Validate the tables once at start-up and build lookups (labels are case-insensitive).
_BY_LABEL = {}
for _row in ACTIONS:
    _lab, _btn, _cls, _how, _dur = _row
    if _cls not in _CLASSES:
        sys.exit(f"Action {_lab!r}: unknown class {_cls!r}")
    if _how.startswith("api:") and _how[4:] not in SPORT_ID:
        sys.exit(f"Action {_lab!r}: {_how!r} is not a name in SPORT_ID")
    if set(_btn) - set(KEYS_BITMAP):
        sys.exit(f"Action {_lab!r}: unknown button(s) {_btn}. Use names from KEYS_BITMAP.")
    _BY_LABEL[_lab.lower()] = _row
_MAP = {}
for _g, _lab in GESTURES.items():
    if _g not in _ALL_GESTURES:
        sys.exit(f"GESTURES: unknown gesture {_g!r}. Detectable: {_ALL_GESTURES}")
    if _lab:
        if _lab.lower() not in _BY_LABEL:
            sys.exit(f"GESTURES: {_g!r} -> {_lab!r} is not a label in ACTIONS")
        _MAP[_g] = _BY_LABEL[_lab.lower()]
for _lab in (ESTOP_ACTION, RESET_ACTION):
    if _lab.lower() not in _BY_LABEL or _BY_LABEL[_lab.lower()][2] != "always":
        sys.exit(f"{_lab!r} must be an 'always' row in ACTIONS")
if not 0 < TURN_YAW_RATE <= 1.5:
    sys.exit("TURN_YAW_RATE must be between 0 and 1.5 rad/s")
if DEFAULT_MODE not in _MODES:
    sys.exit(f"DEFAULT_MODE must be one of {_MODES}")
if DEFAULT_MODE == "risky" and not ALLOW_RISKY:
    sys.exit("DEFAULT_MODE is 'risky' but ALLOW_RISKY is False.")
_DOG_CAM = CAMERA_SOURCE == "dog"
if not _DOG_CAM and not isinstance(CAMERA_SOURCE, int):
    sys.exit('CAMERA_SOURCE must be "dog" or a camera number (0, 1, ...)')
if _DOG_CAM and not ROBOT_CONNECT:
    sys.exit('ROBOT_CONNECT = False needs a local camera (CAMERA_SOURCE = 0, 1, ...)')
if SIT_ACTION.lower() not in _BY_LABEL:
    sys.exit(f"SIT_ACTION {SIT_ACTION!r} is not a label in ACTIONS")
_ESTOP, _RESET = _BY_LABEL[ESTOP_ACTION.lower()], _BY_LABEL[RESET_ACTION.lower()]
_SIT = _BY_LABEL[SIT_ACTION.lower()]


if STRIP_KEY in (ESTOP_KEY, RESET_KEY, SIT_KEY, "m", "y", "q") or STRIP_SIDE not in ("left", "right"):
    sys.exit("STRIP_KEY clashes with another key, or STRIP_SIDE is not 'left'/'right'")


def allowed(cls, mode):
    if cls == "always":
        return True
    if mode == "freeze":
        return cls == "freeze"
    if cls == "risky" and not ALLOW_RISKY:
        return False
    return _MODES.index(cls) <= _MODES.index(mode)


# ---- Gesture logic ----------------------------------------------------------
def _px(lm, w, h):
    return [(q.x * w, q.y * h) for q in lm]              # pixels, so x and y share a scale


def _direction(p, a, b):
    """'up' / 'down' / 'side' for the vector a->b, plus its angle from vertical (deg)."""
    dx, dy = p[b][0] - p[a][0], p[b][1] - p[a][1]
    cos_v = abs(dy) / (math.hypot(dx, dy) or 1e-9)
    angle = math.degrees(math.acos(min(1.0, cos_v)))
    if cos_v < _COS_TOL:
        return "side", angle
    return ("down" if dy > 0 else "up"), angle          # image y grows downward


def hand_shape(lm, w, h):
    """One hand's 21 landmarks -> (shape name or None, index angle from vertical in deg)."""
    p = _px(lm, w, h)
    d = lambda a, b: math.dist(p[a], p[b])
    palm = d(0, 9) or 1e-9
    ext = [d(0, t) > d(0, j) for t, j in zip(_TIPS, _PIPS)]
    ext[0] = d(17, 4) > d(17, 3) and d(4, 5) > 0.5 * palm      # thumb out to the side
    side, angle = _direction(p, 5, 8)                          # index knuckle -> tip
    if (ext[1] and d(5, 8) / palm >= MIN_EXTENSION and d(5, 8) > d(5, 6)
            and (not REQUIRE_OTHERS_CURLED or not any(ext[2:]))):
        if side == "side":   # image x -> the DOG's (camera's) left/right
            to_img_left = p[8][0] < p[5][0]
            side = "left" if to_img_left != CAMERA_MIRRORED else "right"
        return f"point_{side}", angle
    if d(4, 8) < OK_PINCH * palm and all(ext[2:]):
        return "ok", angle
    if ext[0] and not any(ext[1:]):
        return f"thumb_{_direction(p, 2, 4)[0]}", angle
    for pat, name in _PATTERNS:
        if all(x is None or bool(x) == e for x, e in zip(pat, ext)):
            if name == "open":                                    # fingers up or not
                name = "high_five" if _direction(p, 0, 9)[0] == "up" else "palm_up"
            return name, angle
    return None, angle


def _crosses(p1, p2, q1, q2):
    """True if segments p1-p2 and q1-q2 cross in their middle parts (not just touch at ends)."""
    r, s_ = (p2[0] - p1[0], p2[1] - p1[1]), (q2[0] - q1[0], q2[1] - q1[1])
    den = r[0] * s_[1] - r[1] * s_[0]
    if abs(den) < 1e-9:
        return False
    qp = (q1[0] - p1[0], q1[1] - p1[1])
    t, u = (qp[0] * s_[1] - qp[1] * s_[0]) / den, (qp[0] * r[1] - qp[1] * r[0]) / den
    return 0.15 < t < 0.85 and 0.15 < u < 0.85


def _angle(v1, v2):
    c = (v1[0] * v2[0] + v1[1] * v2[1]) / ((math.hypot(*v1) * math.hypot(*v2)) or 1e-9)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _palm_to_camera(p, side):
    """True if the palm (not the back of the hand) faces the camera. side = true 'Left'/'Right'."""
    cross = (p[5][0] - p[0][0]) * (p[17][1] - p[0][1]) - (p[5][1] - p[0][1]) * (p[17][0] - p[0][0])
    return (cross > 0) == (side == "Right")


def _open(p):
    return sum(math.dist(p[0], p[t]) > math.dist(p[0], p[j]) for t, j in zip(_TIPS[1:], _PIPS[1:])) >= 3


def gesture(lms, shapes, sides, w, h):
    """All hands -> gesture name or None (two-hand gestures first, then one hand)."""
    found = [x for x in shapes if x]
    if len(lms) != 2:
        return found[0] if len(found) == 1 else None
    a, b = _px(lms[0], w, h), _px(lms[1], w, h)
    palm = (math.dist(a[0], a[9]) + math.dist(b[0], b[9])) / 2 or 1e-9
    vec = lambda p, i, j: (p[j][0] - p[i][0], p[j][1] - p[i][1])
    if ((_crosses(a[5], a[8], b[5], b[8]) and _angle(vec(a, 5, 8), vec(b, 5, 8)) >= X_MIN_ANGLE)
            or (math.dist(a[0], b[0]) < X_WRIST_TOUCH * palm             # wrists crossed,
                and _angle(vec(a, 0, 9), vec(b, 0, 9)) >= X_MIN_ANGLE   # hands fanned out
                and (a[9][0] - a[0][0]) * (b[9][0] - b[0][0]) < 0          # leaning opposite ways
                and a[9][1] < a[0][1] and b[9][1] < b[0][1])):             # fingers up
        return "X"
    if (math.dist(a[9], b[9]) < PRAYER_TOUCH * palm and math.dist(a[12], b[12]) < PRAYER_TOUCH * palm
            and _direction(a, 0, 12)[0] == "up" and _direction(b, 0, 12)[0] == "up"):
        return "prayer"
    if (math.dist(a[8], b[8]) < HEART_TOUCH * palm and math.dist(a[4], b[4]) < HEART_TOUCH * palm
            and a[8][1] + b[8][1] < a[4][1] + b[4][1]           # index tips above thumb tips
            and min(math.dist(a[4], a[8]), math.dist(b[4], b[8])) > OK_PINCH * palm):  # not both "ok"
        return "heart"
    if (all(_open(p) and _palm_to_camera(p, sd) and _direction(p, 0, 9)[0] != "up"
            for p, sd in ((a, sides[0]), (b, sides[1])))):
        return "both_palm_up"
    if shapes[0] == shapes[1] == "palm_up":                       # backs of hands to the dog
        return None
    if {shapes[0], shapes[1]} == {"point_left", "point_right"}:
        lft, rgt = (a, b) if a[0][0] < b[0][0] else (b, a)        # by wrist x in the image
        return "both_point_out" if lft[8][0] < lft[5][0] else "both_point_in"
    if shapes[0] and shapes[0] == shapes[1]:
        return f"both_{shapes[0]}"
    return found[0] if len(found) == 1 else None


# ---- Sending (runs in the asyncio thread) ------------------------------------
class Sender:
    def __init__(self, conn, log, state):
        self.ps, self.log, self.state = conn.datachannel.pub_sub, log, state

    def sport(self, api_id, param, note):
        """Fire-and-forget Sport API request (same format as publish_request_new)."""
        req = {"header": {"identity": {"id": int(time.time() * 1000) % 2147483648, "api_id": api_id}},
               "parameter": json.dumps(param)}
        self.ps.publish_without_callback(_TOPIC_SPORT, req, "req")
        self.log.writerow([datetime.now().isoformat(timespec="milliseconds"),
                           _TOPIC_SPORT, json.dumps({"api_id": api_id, **param}), note])

    async def turn(self, label, sign):
        """Rotate in place by TURN_DEG (sign +1 = left/counter-clockwise), then StopMove.
        Stops on IMU yaw if available, else after the nominal time. Cancelling it
        (e-stop, quit) still sends StopMove."""
        target, nominal = math.radians(TURN_DEG), math.radians(TURN_DEG) / TURN_YAW_RATE
        use_imu = TURN_USE_IMU and self.state["yaw"] is not None
        prev, turned, t0, el = self.state["yaw"], 0.0, time.monotonic(), 0.0
        try:
            while True:
                el = time.monotonic() - t0
                if use_imu:
                    yaw = self.state["yaw"]
                    turned += abs((yaw - prev + math.pi) % (2 * math.pi) - math.pi)  # unwrapped
                    prev = yaw
                    if turned >= target or el >= nominal * TURN_TIMEOUT_X:
                        break
                elif el >= nominal:
                    break
                self.sport(1008, {"x": 0.0, "y": 0.0, "z": sign * TURN_YAW_RATE}, label)
                await asyncio.sleep(1.0 / TURN_SEND_HZ)
        finally:
            self.sport(1003, {}, "StopMove")
            how = f"IMU {math.degrees(turned):.0f} deg" if use_imu else "timed (no IMU)"
            self.log.writerow([datetime.now().isoformat(timespec="milliseconds"), "-", "-",
                               f"{label}: {how}, {el:.1f} s"])

    async def hold(self, keys, seconds, note):
        frame = {**_NEUTRAL, "keys": keys}
        for _ in range(max(1, round(seconds * SEND_HZ))):
            self.ps.publish_without_callback(_TOPIC_WC, frame)
            self.log.writerow([datetime.now().isoformat(timespec="milliseconds"),
                               _TOPIC_WC, json.dumps(frame), note])
            await asyncio.sleep(_DT)

    async def run(self, row):
        label, buttons, _, how, _ = row
        if how.startswith("light:"):
            req = {"api_id": 1005, "parameter": {"brightness": int(how.split(":")[1])}}
            self.log.writerow([datetime.now().isoformat(timespec="milliseconds"),
                               _TOPIC_VUI, json.dumps(req), label])
            return await asyncio.wait_for(self.ps.publish_request_new(_TOPIC_VUI, req), timeout=5)
        if how.startswith("turn:"):
            return await self.turn(label, int(how.split(":")[1]))
        if how.startswith("api:"):
            api_id = SPORT_ID[how[4:]].get(_motion["mode"])
            if api_id is None:
                self.log.writerow([datetime.now().isoformat(timespec="milliseconds"), "-", "-",
                                   f"{label}: no Sport API number in motion mode {_motion['mode']}, not sent"])
                return
            return self.sport(api_id, API_PARAMS.get(how[4:], {}), label)
        mask = keys_mask(buttons)
        await self.hold(0, NEUTRAL_LEAD_S, "neutral")
        if how == "press":
            await self.hold(mask, PRESS_S, label)
        elif how == "long":
            await self.hold(mask, LONG_PRESS_S, label)
        elif how.startswith("taps:"):
            for _ in range(int(how.split(":")[1])):
                await self.hold(mask, TAP_S, label)
                await self.hold(0, TAP_GAP_S, "neutral")
        await self.hold(0, NEUTRAL_TAIL_S, "neutral")


def resolve_ip():
    if CONN_METHOD != "LocalSTA" or ROBOT_IP:
        return ROBOT_IP
    found = discover_ip_sn(timeout=DISCOVERY_S, device_type="Go2", sn=SERIAL_NUMBER) or {}
    if SERIAL_NUMBER in found:
        return found[SERIAL_NUMBER]
    if len(found) == 1 and not SERIAL_NUMBER:
        return next(iter(found.values()))
    sys.exit(f"Robot not found uniquely ({found}). Set ROBOT_IP or SERIAL_NUMBER.")


# ---- Gesture -> action strip ---------------------------------------------------
def _strip_load(name, dirs):
    """BGRA image for a gesture key or action label, or None (row then shows text)."""
    stem = STRIP_IMAGE_ALIASES.get(name) or (
        name if name in _ALL_GESTURES else re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_"))
    for d in dirs:
        f = os.path.join(_HERE, d, stem + ".png")
        im = cv2.imread(f, cv2.IMREAD_UNCHANGED) if os.path.isfile(f) else None
        if im is not None:
            if im.ndim == 2:
                im = cv2.cvtColor(im, cv2.COLOR_GRAY2BGRA)
            elif im.shape[2] == 3:
                im = cv2.cvtColor(im, cv2.COLOR_BGR2BGRA)
            return im
    print(f"Strip: no {stem}.png for {name!r} in {dirs} -> text instead")
    return None


_STRIP_SRC, _STRIP_TILES = {}, {}


def _strip_tile(name, dirs, size):
    """(BGR tile, alpha 0..1) of size x size, cached per size."""
    key = (name, size)
    if key not in _STRIP_TILES:
        if name not in _STRIP_SRC:
            _STRIP_SRC[name] = _strip_load(name, dirs)
        src, rgb, a = _STRIP_SRC[name], np.zeros((size, size, 3), np.uint8), np.zeros((size, size, 1))
        if src is None:
            cv2.putText(rgb, name[:10], (2, size // 2), cv2.FONT_HERSHEY_SIMPLEX, max(0.25, size / 200), _WHITE, 1)
            a[:] = 1.0
        else:
            sc = size / max(src.shape[:2])
            im = cv2.resize(src, (max(1, int(src.shape[1] * sc)), max(1, int(src.shape[0] * sc))),
                            interpolation=cv2.INTER_AREA)
            oy, ox = (size - im.shape[0]) // 2, (size - im.shape[1]) // 2
            rgb[oy:oy + im.shape[0], ox:ox + im.shape[1]] = im[:, :, :3]
            a[oy:oy + im.shape[0], ox:ox + im.shape[1], 0] = im[:, :, 3] / 255.0
        _STRIP_TILES[key] = (rgb, a)
    return _STRIP_TILES[key]


def draw_strip(view, mode, cand, held):
    """Draw the strip in place; returns its width in pixels (0 = nothing drawn)."""
    rows = [(g, r) for g, r in _MAP.items() if allowed(r[2], mode)]
    if not rows:
        return 0
    h, w = view.shape[:2]
    rh = h // len(rows)                                   # rows always share the full height
    cell = max(8, min(rh - (12 if STRIP_LABELS else 0), int(w * STRIP_MAX_FRAC) // 2))
    sw = 2 * cell
    x0 = w - sw if STRIP_SIDE == "right" else 0
    roi = view[:, x0:x0 + sw]
    roi[:] = (roi * (1.0 - STRIP_ALPHA)).astype(np.uint8)
    for i, (g, r) in enumerate(rows):
        y = i * rh + max(0, (rh - cell - (12 if STRIP_LABELS else 0)) // 2)
        for j, (name, dirs) in enumerate(((g, STRIP_GESTURE_DIRS), (r[0], STRIP_ACTION_DIRS))):
            rgb, a = _strip_tile(name, dirs, cell)
            sub = roi[y:y + cell, j * cell:(j + 1) * cell]
            sub[:] = (rgb * a + sub * (1.0 - a)).astype(np.uint8)
        if STRIP_LABELS:
            cv2.putText(roi, r[0][:18], (2, y + cell + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.35, _WHITE, 1)
        if STRIP_HILITE and g == cand:
            cv2.rectangle(roi, (1, i * rh + 1), (sw - 2, (i + 1) * rh - 2), _GREEN, 2)
            cv2.rectangle(roi, (3, (i + 1) * rh - 7), (3 + int((sw - 6) * min(held, 1.0)), (i + 1) * rh - 4), _GREEN, -1)
    return sw


# ---- Main -------------------------------------------------------------------
def main():
    mode = DEFAULT_MODE
    show_strip = SHOW_STRIP
    print(f"\n=== MODE: {mode.upper()} ===\n{MODE_TEXT[mode]}")
    ans = input(f"Type 'yes' to approve mode '{mode}': ").strip()
    if ans.lower() != "yes":
        sys.exit("Mode not approved. Nothing was sent.")
    if not os.path.exists(_MODEL):
        print("Downloading MediaPipe hand model (once)...")
        urllib.request.urlretrieve(MODEL_URL, _MODEL)
    os.makedirs(_LOG_DIR, exist_ok=True)

    # WebRTC runs in a background asyncio loop; OpenCV + MediaPipe stay on the
    # main thread (macOS requires GUI calls on the main thread).
    loop = asyncio.new_event_loop()
    threading.Thread(target=loop.run_forever, daemon=True).start()
    latest = {"img": None, "n": 0}

    cam = {"src": CAMERA_SOURCE}                           # the camera in use (CAMERA_KEY switches it)

    async def on_track(track):
        while True:
            frame = await track.recv()
            if cam["src"] == "dog":                        # dog video arrives always; used only when selected
                latest["img"], latest["n"] = frame.to_ndarray(format="bgr24"), latest["n"] + 1

    conn = cap = None
    state = {"yaw": None}                                  # latest IMU yaw from the dog

    def on_state(msg):
        try:
            state["yaw"] = float(msg["data"]["imu_state"]["rpy"][2])
        except (KeyError, IndexError, TypeError, ValueError):
            pass
    if ROBOT_CONNECT:
        ip = resolve_ip()
        print(f"Connecting via {CONN_METHOD} to {ip}...")
        conn = UnitreeWebRTCConnection(getattr(WebRTCConnectionMethod, CONN_METHOD), ip=ip)

        async def setup():
            await conn.connect()
            if CHECK_MOTION_MODE:                     # read-only: never changes the mode
                try:
                    resp = await asyncio.wait_for(conn.datachannel.pub_sub.publish_request_new(
                        "rt/api/motion_switcher/request", {"api_id": 1001}), timeout=5)
                    name = json.loads(resp["data"]["data"]).get("name")
                    if name:
                        _motion.update(mode=name, source="read from dog")
                except Exception as e:
                    print(f"Motion mode could not be read ({type(e).__name__}); using '{MOTION_MODE_FALLBACK}'.")
                print(f"Motion mode: {_motion['mode']} ({_motion['source']})")
            if TURN_USE_IMU:
                conn.datachannel.pub_sub.subscribe(_TOPIC_STATE, on_state)
            if _DOG_CAM or "dog" in CAMERA_SOURCES:
                conn.video.add_track_callback(on_track)
                conn.video.switchVideoChannel(True)
        asyncio.run_coroutine_threadsafe(setup(), loop).result(timeout=30)
    if not _DOG_CAM:
        cap = cv2.VideoCapture(CAMERA_SOURCE)
        if not cap.isOpened():
            sys.exit(f"Camera {CAMERA_SOURCE} could not be opened (macOS: allow camera access "
                     "for your terminal in System Settings > Privacy & Security > Camera).")
        print(f"Using local camera {CAMERA_SOURCE}.")

    fh = open(_LOG_PATH, "w", newline="")
    log = csv.writer(fh)
    log.writerow(["wall_time", "topic", "data_json", "note"])
    sender = Sender(conn, log, state) if conn else None
    stamp = lambda: datetime.now().isoformat(timespec="milliseconds")
    log.writerow([stamp(), "-", "-", f"mode approved: {mode}; camera: {CAMERA_SOURCE}"])
    run_row = lambda row: asyncio.run_coroutine_threadsafe(sender.run(row), loop)

    landmarker = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=_MODEL),
        running_mode=vision.RunningMode.VIDEO, num_hands=2,
        min_hand_detection_confidence=MIN_DETECTION_CONF,
        min_hand_presence_confidence=MIN_PRESENCE_CONF,
        min_tracking_confidence=MIN_TRACKING_CONF))

    t0 = time.monotonic()
    seen_n, last_run, fps = 0, 0.0, 0.0
    cand_seen = 0.0                              # last time cand was really detected (DROPOUT_S)
    cand, cand_since = None, 0.0                 # current two-hand gesture and its start
    counted, fired = False, False                # this hold: counted / action sent
    tally, shown, shown_until = {}, "", 0.0      # detections per gesture; big label on screen
    busy, busy_dur, cool_until, last_sent = None, 0.0, 0.0, None
    pending = None                               # ("mode", m, until): mode change waiting for y
    msg, msg_until = "", 0.0              # last event, shown for a few seconds
    blank = np.full((360, 640, 3), 40, np.uint8)
    cv2.putText(blank, "waiting for video...  q = quit", (20, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.8, _WHITE, 2)
    cv2.imshow("Go2 gesture control", blank)    # window exists early so keys work
    print(f"Running in mode {mode}, camera {CAMERA_SOURCE}"
          f"{'' if ROBOT_CONNECT else ', NO ROBOT'}. {'DRY RUN - gestures send nothing. ' if DRY_RUN else ''}"
          f"Keys: {ESTOP_KEY} = EMERGENCY STOP, {RESET_KEY} = RESET, {SIT_KEY} = SIT, m = mode (y approves), q = quit. "
          f"Log: {_LOG_PATH}")

    def dispatch(row, now, by_key=False):
        """Send one ACTIONS row (or pretend to, in DRY_RUN). Returns the status message."""
        nonlocal busy, busy_dur, cool_until, last_sent
        if sender is None:
            log.writerow([stamp(), "-", "-", f"no robot: {row[0]}"])
            return f"NO ROBOT: would send {row[0]}"
        if DRY_RUN and not by_key:
            cool_until = now + row[4] + COOLDOWN_S
            log.writerow([stamp(), "-", "-", f"dry run: {row[0]}"])
            return f"DRY RUN: would send {row[0]}"
        if busy is not None:
            busy.cancel()
        busy, last_sent = run_row(row), row[0]
        busy_dur = 0.0 if row[3].startswith("turn:") else row[4]   # a turn's future ends when the turn ends
        return f"SENT: {row[0]}"
    try:
        while True:
            now = time.monotonic()
            if cap is not None:                           # local camera: grab here
                ok, frame = cap.read()
                if ok:
                    latest["img"], latest["n"] = frame, latest["n"] + 1
            img = latest["img"]
            if img is not None and latest["n"] != seen_n and now - last_run >= _MIN_GAP_S:
                seen_n, fps, last_run = latest["n"], 1.0 / max(now - last_run, 1e-6), now
                h0, w0 = img.shape[:2]
                small = cv2.resize(img, (INFER_WIDTH, round(h0 * INFER_WIDTH / w0)))
                rgb = mp.Image(image_format=mp.ImageFormat.SRGB,
                               data=cv2.cvtColor(small, cv2.COLOR_BGR2RGB))
                result = landmarker.detect_for_video(rgb, int((now - t0) * 1000))
                view = img.copy()
                hands = result.hand_landmarks
                labels, sides = [], []
                for i, lm in enumerate(hands):
                    g, ang = hand_shape(lm, w0, h0)
                    labels.append(g)
                    pts = [(int(q.x * w0), int(q.y * h0)) for q in lm]
                    col = _GREEN if g else _YEL
                    for a, b in _CONNS:
                        cv2.line(view, pts[a], pts[b], col, 2)
                    for pt in pts:
                        cv2.circle(view, pt, 3, _WHITE, -1)
                    xs, ys = [x for x, _ in pts], [y for _, y in pts]
                    # MediaPipe assumes a mirrored (selfie) image; flip unless CAMERA_MIRRORED.
                    side = result.handedness[i][0].category_name
                    if not CAMERA_MIRRORED:
                        side = {"Left": "Right", "Right": "Left"}.get(side, "?")
                    sides.append(side)
                    cv2.rectangle(view, (min(xs) - 10, min(ys) - 10), (max(xs) + 10, max(ys) + 10), col, 2)
                    cv2.putText(view, f"{side}: {g or 'none'} ({ang:.0f} deg)",
                                (min(xs) - 10, min(ys) - 18 if i == 0 else max(ys) + 32),  # 2nd hand: below
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)

                # Gesture with hold time, mode check, cooldown and busy check
                raw = gesture(hands, labels, sides, w0, h0)
                # brief detection dropout (<= DROPOUT_S): keep holding the same gesture
                g2 = cand if (not raw and cand and now - cand_seen <= DROPOUT_S) else raw
                if g2 != cand:
                    cand, cand_since, counted, fired = g2, now, False, False
                if raw:
                    cand_seen = now
                row = _MAP.get(cand)
                lab = row[0] if row else None
                is_stop = row is _ESTOP
                held = ((now - cand_since) / (ESTOP_HOLD_S if is_stop else HOLD_S)
                        if cand and not fired else 0.0)
                if busy is not None and busy.done():
                    busy, cool_until = None, now + busy_dur + COOLDOWN_S
                if cand and held >= 1.0 and not counted:        # detected: count + show once
                    counted, tally[cand] = True, tally.get(cand, 0) + 1
                    shown, shown_until = cand + (f" -> {lab}" if lab else ""), now + 3.0
                    if row and not allowed(row[2], mode):
                        shown += f" (blocked in {mode})"
                    log.writerow([stamp(), "-", "-", f"detected: {shown}"])
                if is_stop and held >= 1.0:                       # e-stop: no busy/cooldown/skip
                    fired, pending, msg_until = True, None, now + 3.0
                    msg = dispatch(row, now, by_key=ESTOP_GESTURE_IN_DRY_RUN)
                    print(msg)
                # a mapped gesture still held when busy/cooldown ends is sent then
                elif (row and held >= 1.0 and allowed(row[2], mode) and busy is None
                        and now >= cool_until and pending is None):
                    fired, msg_until = True, now + 3.0
                    if SKIP_IF_SAME and lab == last_sent:
                        msg = f"already sent: {lab}"
                    else:
                        msg = dispatch(row, now)
                if pending and now > pending[2]:
                    pending, msg, msg_until = None, "confirmation timed out", now + 3.0
                status = ("SENDING..." if busy is not None else
                          f"COOLDOWN {cool_until - now:.1f}s" if now < cool_until else "ready")
                if now < msg_until:
                    status += f" | {msg}"

                # Overlay
                n = len(hands)
                cv2.putText(view, f"Hands: {n}/2", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                            _GREEN if n == 2 else _RED, 2)
                cv2.putText(view, f"MODE: {mode.upper()}", (170, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                            _YEL, 2)
                if pending:
                    what = f"Press y to approve mode {pending[1].upper()}"
                    cv2.putText(view, f"{what} ({pending[2] - now:.0f}s)", (10, 150),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.0, _YEL, 3)
                cv2.putText(view, f"{status}   {fps:.0f} fps   {ESTOP_KEY} = STOP   {RESET_KEY} = RESET   {SIT_KEY} = SIT   "
                            f"m = mode   {STRIP_KEY} = strip   q = quit"
                            + ("   [DRY RUN]" if DRY_RUN else ""),
                            (10, h0 - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.6, _WHITE, 2)
                if cand and not fired and (row or not counted):
                    cv2.rectangle(view, (10, 45), (10 + int(200 * min(held, 1.0)), 60), _GREEN, -1)
                    cv2.rectangle(view, (10, 45), (210, 60), _WHITE, 1)
                    waiting = (row and held >= 1.0 and allowed(row[2], mode)
                               and (busy is not None or now < cool_until))
                    cv2.putText(view, cand + ("" if not waiting else "   WAITING (dog busy) - keep holding"
                                              if busy is not None else f"   WAITING {cool_until - now:.1f} s - keep holding"),
                                (220, 59), cv2.FONT_HERSHEY_SIMPLEX, 0.5, _YEL if waiting else _WHITE, 1)
                if now < shown_until:
                    cv2.putText(view, shown, (10, 105), cv2.FONT_HERSHEY_SIMPLEX, 1.4, _GREEN, 3)
                sw = draw_strip(view, mode, cand, held) if show_strip else 0
                tx = w0 - 260 - (sw if STRIP_SIDE == "right" else 0)   # counters stay left of the strip
                for k, (name, c) in enumerate(sorted(tally.items())):
                    cv2.putText(view, f"{name}: {c}", (tx, 30 + 22 * k),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55, _WHITE, 2)
                if WINDOW_SCALE != 1.0:
                    view = cv2.resize(view, None, fx=WINDOW_SCALE, fy=WINDOW_SCALE)
                cv2.imshow("Go2 gesture control", view)

            key = cv2.waitKey(1) & 0xFF
            now = time.monotonic()
            if key in (ord(ESTOP_KEY), ord(RESET_KEY)):
                pending = None
                msg, msg_until = dispatch(_ESTOP if key == ord(ESTOP_KEY) else _RESET, now, True), now + 3.0
                print(msg)
            elif key == ord(SIT_KEY):
                msg = (dispatch(_SIT, now, True) if allowed(_SIT[2], mode)
                       else f"blocked in {mode}: {_SIT[0]}")
                msg_until = now + 3.0
                print(msg)
            elif key == ord("m"):
                nxt = _MODE_CYCLE[(_MODE_CYCLE.index(mode) + 1) % len(_MODE_CYCLE)] \
                    if mode in _MODE_CYCLE else _MODE_CYCLE[-1]
                pending = ("mode", nxt, now + CONFIRM_WINDOW_S)
                print(f"\nMode {nxt.upper()}: {MODE_TEXT[nxt]}\nPress y in the video window to approve.")
            elif key == ord("y") and pending and now <= pending[2]:
                mode, msg = pending[1], f"mode approved: {pending[1]}"
                log.writerow([stamp(), "-", "-", msg])
                pending, msg_until = None, now + 3.0
                print(msg)
            elif key == ord(STRIP_KEY):
                show_strip = not show_strip
            elif key == ord(CAMERA_KEY):
                srcs = [x for x in CAMERA_SOURCES if x != "dog" or conn is not None] or [cam["src"]]
                nxt = srcs[(srcs.index(cam["src"]) + 1) % len(srcs)] if cam["src"] in srcs else srcs[0]
                if cap is not None:
                    cap.release()
                    cap = None
                if nxt != "dog":
                    cap = cv2.VideoCapture(nxt)
                    if not cap.isOpened():
                        cap.release()
                        cap = None
                cam["src"] = nxt
                latest["img"] = None                       # no stale frame from the old camera
                msg = (f"camera: {nxt}" if nxt == "dog" or cap is not None
                       else f"camera {nxt} could not be opened (press {CAMERA_KEY} again)")
                msg_until = now + 3.0
                log.writerow([stamp(), "-", "-", msg])
                print(msg)
            elif key in (ord("q"), 27):
                break
    finally:
        landmarker.close()
        cv2.destroyAllWindows()
        if cap is not None:
            cap.release()
        try:
            if busy is not None and not busy.done():           # e.g. a turn: stop it first
                busy.cancel()
                time.sleep(0.3)
            asyncio.run_coroutine_threadsafe(sender.hold(0, NEUTRAL_TAIL_S, "neutral"), loop).result(5)
            asyncio.run_coroutine_threadsafe(conn.disconnect(), loop).result(5)
        except Exception:
            pass
        fh.close()
        print(f"Log saved: {_LOG_PATH}")


if __name__ == "__main__":
    main()

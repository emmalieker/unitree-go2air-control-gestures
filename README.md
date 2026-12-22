# Unitree Go2 Air Control (Gestures) – hand-gesture control for the Go2 Air robot dog

Control a **Unitree Go2 robot dog** (quadruped) with **hand gestures** seen by its own front camera (or a laptop camera). There is a safety mode that limits which actions can be sent. This is the gesture version of [unitree-go2air-control-keyboard](https://github.com/emmalieker/unitree-go2air-control-keyboard): it uses the same action table and safety modes.

![Demo: pointing both index fingers down makes the Go2 sit, pointing them up makes it stand again](Demo_Go2_gesture_loop.gif)

![Every gesture the script can detect, and which action each one is mapped to](docs/gestures.png)

[MediaPipe Hand Landmarker](https://ai.google.dev/edge/mediapipe/solutions/vision/hand_landmarker) tracks up to two hands in the video. A gesture that is held for `HOLD_S` (default 0.8 s) is sent as a *virtual remote-control button press* on the `rt/wirelesscontroller` WebRTC topic. This is the same message the Unitree app sends when a remote is used, so it needs no jailbreak and no SDK/EDU access. Connection and video are handled by [unitree_webrtc_connect](https://github.com/legion1581/unitree_webrtc_connect). The controller message format comes from [legion1581/unitree_ui – remote-control.md](https://github.com/legion1581/unitree_ui/blob/main/docs/remote-control.md).

> **Tested on:** Go2 Air, firmware V1.1.11, macOS, over the local Wi-Fi network (STA mode). Sit Down, Stand up and heart → Love were tested live on the dog. X, both_fist and both_palm_up have had the least testing on real hands. Other models and firmware versions are untested. Firmware ≥ 1.1.15 needs a per-device AES key (see the library README).

## Default gestures

| Gesture | Action | Buttons | Mode class |
|---|---|---|---|
| `X` (wrists or index fingers crossed) | **Soft emergency stop (Damping)** – held only 0.3 s | L2+B | always allowed |
| `both_point_up` | Reset / Stand up from a fall | L2+X | always allowed |
| `both_point_down` | Sit Down | R1+B | stationary |
| `heart` | Love | R2+Y | stationary |
| `both_fist` | Greet | L1+A | stationary |
| `both_palm_up` | Shake Hands | R2+B | stationary |
| `both_victory` | Dance | L1+B | move |
| `both_point_left` | Turn left 360° in place (dog's left) | Sport API Move | move |
| `both_point_right` | Turn right 360° in place (dog's right) | Sport API Move | move |

The turns send the Sport API `Move` command (yaw rate `TURN_YAW_RATE`, default 0.8 rad/s) and stop with `StopMove` when the dog's IMU yaw has turned `TURN_DEG` (or after a timeout). The dog must be standing. The e-stop interrupts a turn.

A gesture fires once per hold. To repeat it, lower your hands or change gesture, then show it again once the action has finished plus `COOLDOWN_S` (default 0.5 s). Action durations come from `MEASURED_FINISH_S`: the time from the button press until the dog stopped moving, measured on a Go2 Air (2 recordings per action, 20 Hz body state). Dance is provisional (15 s; the 12 s recording ended mid-dance). Set `SKIP_IF_SAME = True` to block repeats.

All other detectable gestures (one-hand shapes and `both_<shape>`) are listed as commented-out rows in `GESTURES`. Uncomment a row and give it an action label from `ACTIONS` to use it. Mapped or not, every detected gesture is shown in the video window and counted. Left and right always mean the **dog's** left and right, as its camera sees you (your right and left).

### What the actions look like

Rendered in a MuJoCo digital twin of the Go2 from joint motions recorded on a real Go2 Air. Actions marked "not mapped" can be added to this script's mapping (same remote button combos).

<table>
<tr><td align="center"><img src="docs/actions/damping.gif" height="120" alt="Damping (soft e-stop)"><br><code>X</code> Damping (soft e-stop)</td><td align="center"><img src="docs/actions/stand_up.gif" height="120" alt="Stand up / reset"><br><code>both_point_up</code> Stand up / reset</td><td align="center"><img src="docs/actions/sit_down.gif" height="120" alt="Sit Down"><br><code>both_point_down</code> Sit Down</td><td align="center"><img src="docs/actions/stretch.gif" height="120" alt="Stretch"><br>Stretch<br><sub>not mapped in this script</sub></td></tr>
<tr><td align="center"><img src="docs/actions/shake_hands.gif" height="120" alt="Shake Hands"><br><code>both_palm_up</code> Shake Hands</td><td align="center"><img src="docs/actions/greet.gif" height="120" alt="Greet"><br><code>both_fist</code> Greet</td><td align="center"><img src="docs/actions/love.gif" height="120" alt="Love"><br><code>heart</code> Love</td><td align="center"><img src="docs/actions/reset_from_sit.gif" height="120" alt="Reset from sitting"><br><code>both_point_up</code> Reset from sitting</td></tr>
<tr><td align="center"><img src="docs/actions/pounce.gif" height="120" alt="Pounce"><br>Pounce<br><sub>not mapped in this script</sub></td><td align="center"><img src="docs/actions/jump_forward.gif" height="120" alt="Jump Forward"><br>Jump Forward<br><sub>not mapped in this script</sub></td><td align="center"><img src="docs/actions/dance.gif" height="120" alt="Dance"><br><code>both_victory</code> Dance</td></tr>
<tr><td align="center"><img src="docs/actions/wiggle_hips.gif" height="120" alt="Wiggle hips"><br><code>both_rock</code> Wiggle hips<br><sub>untested in this script</sub></td><td align="center"><img src="docs/actions/roll_over.gif" height="120" alt="Roll over"><br><code>both_thumb_down</code> Roll over<br><sub>risky mode only; padded clear area</sub></td><td align="center"><img src="docs/actions/front_flip.gif" height="120" alt="Front flip"><br><code>both_call</code> Front flip<br><sub>risky mode only; padded clear area</sub></td></tr>
</table>

## Safety modes

![Safety modes: risky includes move includes stationary includes freeze; 0 and 1 work in every mode](docs/safety_modes.png)

| Mode | What can be sent |
|---|---|
| `stationary` (default) | Moves in place: sit, stretch, shake hands, greet, love, plus everything in `freeze` |
| `move` | Jumping, dancing, turns and walking modes, plus everything in `stationary` (gestures are sent directly, no key press, because both hands are busy) |
| `risky` | Everything, including flips, handstand and two-leg moves. Chosen like the other modes (`m`, then `y`); `m` cycles stationary → move → risky → freeze. `ALLOW_RISKY = False` removes it completely. Only on a large padded clear area. |
| `freeze` | No body motion: head light, searchlight, obstacle avoidance on/off, buzzer |

The `ACTIONS` table lists every action we know of (the same table as the keyboard menu). **Rows that are commented out have not yet been tested on our Go2 Air**; the script header lists them. The in-place turns are mapped by default but have not yet been tried on the dog. Sport API actions use the number for the dog's motion mode (`normal` or `mcf`), read once at start with the read-only `motion_switcher` CheckMode request.

- **The soft emergency stop (gesture `X` or key `0`) works in every mode**, ignores the cooldown and is sent even in `DRY_RUN`. The dog lowers itself and goes limp.
- **Key `1` = Reset / Stand up from a fall also works in every mode.** Note that this one does move the body.
- The start mode is approved in the terminal by typing `yes`. Actions not allowed in the current mode are shown as "blocked" and not sent.

## Keys (video window focused)

| Key | Function |
|---|---|
| `0` | Soft emergency stop (L2+B) |
| `1` | Reset / Stand up from a fall (L2+X) |
| `2` | Sit Down (R1+B), blocked in `freeze` |
| `m`, then `y` | Pick the next mode, then approve it |
| `c` | Next camera (`CAMERA_SOURCES`: dog/twin camera, laptop camera 0, camera 1) |
| `q` / Esc | Quit |

## Setup

```bash
brew install portaudio        # macOS only; needed by a dependency of unitree_webrtc_connect
pip install -r requirements.txt
python3 go2_gesture.py
```

**Try it on the digital twin first:** with [unitree-go2air-digital-twin](https://github.com/emmalieker/unitree-go2air-digital-twin) next to this repo, run `python run_with_twin.py` with your venv's Python (macOS and Windows; it starts the twin if none is running) (set `CAMERA_SOURCE = 0` to use the laptop camera, since the twin's camera does not show your hands).

Put the robot and the laptop on the same Wi-Fi network and **close the Unitree app**, because the robot accepts only one WebRTC client at a time. The script finds the robot automatically. If that fails, set `ROBOT_IP` or `SERIAL_NUMBER` in the master values. The hand model (`hand_landmarker.task`) is downloaded next to the script on the first run.

To try the gestures without the robot, set `ROBOT_CONNECT = False` and `CAMERA_SOURCE = 0` (laptop camera). Set `DRY_RUN = True` to detect and display gestures without sending them.

## Configuration

Everything is set in the **MASTER VALUES** block at the top of `go2_gesture.py`: connection, camera source, dry run, default mode, `ALLOW_RISKY`, motion-mode read and fallback, detection thresholds, hold and cooldown times, and the `GESTURES` mapping. The `ACTIONS` reference table `(label, buttons, mode class, how, duration_s)` sits directly below it. Every action sent is logged with timestamps to `logs/` (git-ignored).

## Author

Emma L. D. Lieker, 2026-12-09 (2.9.4: 2026-12-11), version 2.9.4

## Acknowledgements

Thanks to ARAYA Inc., Tokyo, Japan, for letting me use their Unitree Go2 Air to develop and test these scripts.

## License and citation

[MIT](LICENSE). If you use this in your work, please cite it using [CITATION.cff](CITATION.cff) (GitHub's "Cite this repository" button).

## ⚠️ Disclaimer

Use at your own risk. Gesture detection can misfire. Always keep a clear area around the robot and keep the physical remote in hand as an independent stop (L2+B). This project is not affiliated with Unitree Robotics.

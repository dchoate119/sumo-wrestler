# Sumo-Wrestler

**Fully autonomous sumo robot:** 

At the start of the match, the robot finds and chases its opponent using overhead tracking, detects contact with an ultrasonic sensor, then flips the opponent while pushing out of the ring.

An overhead camera tracks both robots, while a behavior tree on board an Arduino UNO Q acts as the brain.

## Demo

**Match day** (2x speed)

![Sumo match](docs/battle.gif)

**Full system: overhead tracker and match state (without flipper attached)** (2x speed)

https://github.com/user-attachments/assets/6bc22581-db99-4472-9554-49d06bf0a332

**Tracker view: chasing the opponent (with flipper attached)**

https://github.com/user-attachments/assets/69e8fe3d-99cc-45d5-bc30-0b4f7dc397ee

## How it works

![System diagram](docs/system.png)

1. **See**: the laptop tracks both robots and sends positions at ~30 Hz.
2. **Decide**: the UNO Q adds ultrasonic reading and runs behavior tree at 20 Hz.
3. **Act**: the UNO Q drives the wheels and triggers LEGO flipper.

### Behavior tree

![tree](docs/tree_layout.png)

The first behavior whose condition is true runs.

| | Behavior | When | What it does |
|---|---|---|---|
| 1 | **Lost** | pushed out of the ring | stops, and the laptop plays a sad song |
| 2 | **Idle** | match not started, or no vision data for 0.3 s | stops |
| 3 | **Teleop** | someone is using the optional manual override | follows the operator, but won't drive out of the ring |
| 4 | **Edge escape** | within 20 cm of the edge and facing it | drives toward the center until 40 cm from the edge |
| 5 | **Flip** | ultrasonic reads under 18 cm, 1.5 s since last flip | fires the flipper and keeps pushing |
| 6 | **Attack** | opponent within 40 cm and 15° of straight ahead | drives at it at full speed |
| 7 | **Chase** | opponent seen | turns and drives toward it |
| 8 | **Search** | nothing else applies | spins in place |

## Layout

```
laptop/            vision system (runs on the laptop)
  config.yaml      camera, tag IDs and sizes, tape color, robot size
  make_tags.py     print the AprilTags -> tags.pdf
  view_tags.py     live check that the camera sees the tags
  calibrate.py     survey floor tags + ring -> calibration.json
  track.py         live tracker; publishes the state over MQTT
  opponent.py      opponent finder used by track.py
  geometry.py      shared detection and floor-geometry helpers
  lego_bridge.py   MQTT flip -> LEGO double motor over BLE
  teleop.py        keyboard teleop window; publishes teleop over MQTT
  sad_song.py      played by track.py when we're pushed out
  mosquitto.conf   local MQTT broker
python/main.py     UNO Q Linux side: MQTT in, ticks the tree, drive/flip out
python/bt.py       behavior tree (test_bt.py: scenario tests)
sketch/            UNO Q microcontroller: drive(), distance(), imu_read()
docs/              screenshots
```

## Vision system

An iPhone (via DroidCam) looks down at the ring. Positions are in cm on the
floor, measured from the anchor tag's corner.

- **Floor tags** (AprilTags 21–24) map the image to the floor every frame, so a
  bumped camera doesn't break tracking.
- **Our robot** has tag 20 on top for position and heading.
- **The ring** is found once, at calibration, from the blue tape.
- **The opponent** needs no tag: it's the biggest object in the ring that isn't
  the floor or our robot.

### MQTT state

`track.py --mqtt` publishes one JSON message per frame (about 30 Hz) to
`dchoate119/sumo/state` (default broker `test.mosquitto.org`; we use
`--broker localhost`):

```json
{"t": 1729361234.52, "mode": "auto", "seen": true, "held": false,
 "x": 150.0, "y": 56.0, "heading": -90.0,
 "edge": 33.5, "edge_bearing": 0.0, "center_bearing": -180.0, "out": false,
 "opp_seen": true, "opp_x": 200.0, "opp_y": 100.0,
 "opp_edge": 67.5, "opp_dist": 66.6, "opp_bearing": 131.3}
```

| field | meaning |
|---|---|
| `t` | laptop time (s), to spot stale data |
| `mode` | `idle` (robot holds still) or `auto` (behavior tree runs) |
| `seen` | our tag was found; if false, the pose fields are left out |
| `held` | tag lost for under 0.5 s; the pose is the last one seen |
| `x`, `y`, `heading` | our position (cm) and heading (deg, from +x toward +y) |
| `edge` | cm to the ring's inner edge, negative once past it |
| `edge_bearing` | direction to the nearest edge point, relative to our heading |
| `center_bearing` | direction to the ring center, relative to our heading |
| `out` | fully past the edge for 0.5 s; stays true until reset |
| `opp_seen` | opponent found; if false, the `opp_` fields are left out |
| `opp_held` | opponent lost for under 0.5 s; its position is the last one found |
| `opp_x`, `opp_y`, `opp_edge` | opponent position and its distance to the edge |
| `opp_dist`, `opp_bearing` | cm and direction from us to the opponent (only when `seen`) |

Bearings are degrees in [-180, 180), 0 = straight ahead.

When `track.py` quits, it sends one last message with `seen` and `opp_seen` false.

### MQTT topics

All under `dchoate119/sumo/` on a local broker on the laptop.

| topic | from → to | content |
|---|---|---|
| `state` | laptop → UNO Q | see above, ~30 Hz |
| `behavior` | UNO Q → laptop | running behavior name, retained, shown in `track.py` |
| `flip` | UNO Q → laptop | one message per flip, never repeated |
| `teleop` | laptop → UNO Q | `{"l", "r", "flip"}`, 20 Hz, only while keys are held |

The teleop **hold** button publishes `{"l": 0, "r": 0}` while pressed, so the
robot stands still under teleop instead of returning to auto.

## Run it

Install requirements and create tags:

```
pip install -r laptop/requirements.txt
python laptop/make_tags.py      # print tags.pdf at 100% scale
python laptop/view_tags.py      # check the camera sees every tag
```

For each match:

1. Put the floor tags down (off the tape), then `python laptop/calibrate.py`:
   `c` capture, `m` check the tape mask, `s` save.
2. Start the board app (from the workspace root): `python3 tools/deploy.py sumo-wrestler`
3. Terminal 1: `mosquitto -c laptop/mosquitto.conf -v`
4. Terminal 2: rest the flipper arm down, then `python laptop/lego_bridge.py`
   (needs Python 3.14).
5. Terminal 3: `python laptop/track.py --mqtt --broker localhost`. Space
   start/stop, `r` reset `out`, `o` opponent mask, `q` quit.
6. Optional, terminal 4: `python laptop/teleop.py`. WASD drive, Shift fast,
   Space hold, F flip. Only works after the match is started.

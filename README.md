# AstraPlan-UAV Agentic Software

Agentic software for a natural-language drone mission agent (AI Agents for Engineers, CMU Fall 2026).
An operator types a mission in plain English, an LLM picks one action at a time, a deterministic
safety layer checks every action, and the drone (simulator or real) executes it.

Everything here sits between the LLM and the drone's own flight controller firmware, which is
never modified. The software does not depend on which LLM, simulator, camera, or drone is used:
those plug in behind a small set of placeholder functions.

## Architecture

Two loops run at different speeds and share the same `Sensing`, `Control`, and `Safety` objects.

```
FAST LOOP (background threads, ~30 Hz)       SLOW LOOP (main thread, one LLM step every few s)
--------------------------------------       -------------------------------------------------
Sensing.loop():                              UI gets the mission
  camera frame -> YOLO -> depth -> view      LLM writes one action, e.g. move_forward(2)
  drone state                                tools.parse_action()      -> (name, args)
Safety.watch():                              Safety.check_action()     -> approved / blocked
  battery low       -> land                  tools.execute_action()    -> Control
  anything < 0.4 m  -> stop                  wait for Control.is_done() or a safety stop
  tracked object approaching -> stop         result goes back to the LLM, UI shows the step
```

- The fast loop never waits on the LLM, so safety reacts at camera speed.
- The LLM only sees the tools in `llm/tools.py`. Velocity and stop commands are reserved for
  safety and are not exposed to the LLM.
- Safety never depends on the LLM.

## Layout

```
agentic_software/
  main.py              entry point, wires modules together (to be rewritten, see Status)
  common/data_types.py shared dataclasses
  llm/tools.py         tools the LLM can call + action parsing
  sensing/sensing.py   camera -> YOLO -> depth -> objects; state; background capture loop
  control/control.py   high-level commands to the drone's own flight controller
  safety/safety.py     per-action checks + background watchdog
  ui/ui.py             terminal interface (rich)
```

### `common/data_types.py`

| Class         | Holds |
|---------------|-------|
| `state`       | drone position from takeoff (m), yaw/pitch/roll (rad), battery (%), timestamp |
| `detection`   | one object: label, confidence, track id, pixel box (u/v), position relative to drone (m), distance, real size |
| `view`        | one camera frame: image size, list of detections, nearest depth reading, timestamp |
| `safety_result` | approved (bool) + reason |
| `step_log`    | one loop step: action, safety result, result text, drone state |

### `llm/tools.py`

The LLM writes plain text like `move_forward(2)`. `parse_action` extracts the name and numeric
arguments with a regex, safety checks them, then `execute_action` runs the tool.

| Tool | Effect |
|------|--------|
| `detect_objects()` | latest objects, as text (label, distance, position, size) |
| `my_state()` | latest position, heading, battery, as text |
| `move_forward/backward/left/right/up/down(d)` | move `d` meters relative to the drone |
| `turn(angle)` | turn `angle` degrees, positive = left |
| `takeoff(height)`, `land()`, `done()` | flight / end of mission |

Tools need `tools.setup(sensing, control)` to be called once before use.

### `sensing/sensing.py`

`Sensing` captures a frame, runs YOLOv8 tracking (`ultralytics`) so objects keep the same id
across frames, then uses the depth image and camera intrinsics (`fx, fy, cx, cy`) to compute each
object's position, distance, and size in meters. `start()` runs this in a background thread.
History is kept in capped `deque`s (default last 300 entries).

### `control/control.py`

`Control` sends high-level commands (position targets, velocity) to the drone's own flight
controller; the drone's PIDs are never touched. Commands are non-blocking: `move()` sets a
target and returns, and `is_done()` reports when it has been reached. Internally the drone is
addressed in NED (north, east, down); `body_to_ned` converts from our frame.

### `safety/safety.py`

- **Watchdog** (`start()`, background): lands on low battery (< 20%), stops if anything in the
  depth image is within 0.4 m, stops if a tracked object closes in faster than the drone is
  flying (i.e. it is moving toward the drone). Acts once per new condition so the LLM can still
  back away.
- **`check_action`** (before each LLM action): only `land` is allowed on low battery; forward
  moves are blocked while a tracked object ahead is approaching.

Thresholds are constructor arguments: `Safety(sensing, control, min_distance=0.4, margin=0.2, min_battery=20.0, rate=30)`.

## Conventions

- **Frame:** x forward, y left, z up, meters. `state` is measured from the takeoff spot;
  `detection` positions are relative to the drone.
- **Angles:** radians everywhere in code. The LLM's `turn` tool and `my_state` text use degrees.
- **Pixels:** `u` across from the left edge, `v` down from the top edge.

## Hardware placeholders

Simulator and real-drone versions are meant to be subclasses that replace only these:

| Class | Method | Returns / does |
|-------|--------|----------------|
| `Sensing` | `get_image()` | `(rgb, depth)` numpy images; BGR color, depth in meters |
| `Sensing` | `read_state()` | a `state` |
| `Control` | `get_position()` | `(north, east, down, yaw)` |
| `Control` | `send_target(n, e, d, yaw)` | fly to a position target |
| `Control` | `send_takeoff(h)`, `send_land()` | takeoff / land |
| `Control` | `send_velocity(vn, ve, vd, yaw_rate)`, `send_speed(s)` | velocity command / max speed |

Camera intrinsics are passed to `Sensing(fx, fy, cx, cy)`.

## Setup

Python 3.10+ (the code uses `X | Y` type syntax).

```
pip install -r requirements.txt
```

Run from inside `agentic_software/` so `from common.data_types import ...` resolves.
YOLOv8 weights (`yolov8n.pt`) download automatically on first run.

## Status

Done: data types, tools + parsing, sensing pipeline and background loop, control logic,
safety watchdog and action checks, terminal UI.

To do:
- Rewrite `main.py` to create the objects, start the fast loops, and run the LLM loop with
  `step_log`s (the current file is an early draft and uses outdated types).
- LLM wrapper (`llm/model.py`): load the model, system prompt listing the tools and the
  `name(args)` format.
- Simulator subclasses (`SimSensing`, `SimControl`) once the simulator is chosen; real-drone
  subclasses later.
- Evaluation: a set of mission prompts scored on success, steps, safety blocks, and replans.

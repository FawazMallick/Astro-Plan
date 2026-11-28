'''This module will will have the utilities and skills for the LLM to access'''


# Imports
import math
import re

# Sensing and Control objects the tools use, set once by main.py via setup()
sensing = None
control = None

def setup(sensing_obj, control_obj):
    global sensing, control
    sensing = sensing_obj
    control = control_obj

'This section will have the tools'
#########
# Tools #
#########

# Sensing tools

def detect_objects():
    v = sensing.latest_view()
    if v is None or not v.objects:
        return "No objects detected"
    return "; ".join(
        f"{o.label} {o.distance:.1f} m away (forward {o.x:.1f}, left {o.y:.1f}, up {o.z:.1f}, size {o.width:.1f}x{o.height:.1f} m)"
        for o in v.objects
    )

def my_state():
    s = sensing.latest_state()
    if s is None:
        return "State unknown"
    return f"Position from takeoff: forward {s.x:.1f}, left {s.y:.1f}, up {s.z:.1f} m; heading {math.degrees(s.yaw):.0f} deg; battery {s.battery:.0f}%"

# Movement Tools (meters)

def move_forward(d):
    control.move_forward(d)
    return f"Moving forward {d} m"

def move_backward(d):
    control.move_backward(d)
    return f"Moving backward {d} m"

def move_up(d):
    control.move_up(d)
    return f"Moving up {d} m"

def move_down(d):
    control.move_down(d)
    return f"Moving down {d} m"

def turn(angle):  # LLM gives degrees (positive = left), control uses radians
    control.turn(math.radians(angle))
    return f"Turning {angle} deg"

def move_left(d):
    control.move_left(d)
    return f"Moving left {d} m"

def move_right(d):
    control.move_right(d)
    return f"Moving right {d} m"

# Flight Tools

def takeoff(height=1.0):
    control.takeoff(height)
    return f"Taking off to {height} m"

def land():
    control.land()
    return "Landing"

def done():
    return "Mission complete"

'This section will have the code to execute the tools'

# Name the LLM writes -> function to run
TOOLS = {
    "detect_objects": detect_objects,
    "my_state": my_state,
    "move_forward": move_forward,
    "move_backward": move_backward,
    "move_up": move_up,
    "move_down": move_down,
    "move_left": move_left,
    "move_right": move_right,
    "turn": turn,
    "takeoff": takeoff,
    "land": land,
    "done": done,
}

# Step 1: LLM text -> (name, args). Safety checks these before anything runs.
# Returns (None, error message) if the text can't be used.
def parse_action(action: str):
    # Find "name(args)" e.g. move_forward(2.0)
    match = re.search(r"(\w+)\((.*?)\)", action.strip())
    if not match:
        return None, f"Could not parse action: {action}"

    name, arg_text = match.groups()
    if name not in TOOLS:
        return None, f"Unknown action: {name}"

    try:
        args = [float(a) for a in arg_text.split(",") if a.strip()]
    except ValueError:
        return None, f"Arguments must be numbers: {action}"
    return name, args

# Step 2: run the tool (only after safety approved it)
def execute_action(name: str, args: list) -> str:
    # Errors go back to the LLM as text so it can retry
    try:
        return TOOLS[name](*args)
    except Exception as e:
        return f"Error running {name}: {e}"






from dataclasses import dataclass

# Drone state, measured from the takeoff spot (m, rad, %)
# x forward, y left, z up (as the drone faced at takeoff); yaw positive = turned left
@dataclass
class state:
    x: float
    y: float
    z: float
    yaw: float
    pitch: float
    roll: float
    battery: float
    timestamp: float  # s

# One object seen by the camera
@dataclass
class detection:
    label: str
    confidence: float
    track_id: int  # same object keeps the same id across frames, -1 if not tracked yet
    # Bounding box in the image (pixels: u across from left, v down from top)
    u_min: int
    v_min: int
    u_max: int
    v_max: int
    # Position relative to the drone, from depth camera (m)
    x: float
    y: float
    z: float
    distance: float
    # Real-world size of the object (m)
    width: float
    height: float

# Everything the camera sees in one frame
@dataclass
class view:
    width: int    # pixels
    height: int   # pixels
    objects: list[detection]
    closest: float    # m, nearest thing in the depth image (any pixels, not just YOLO objects)
    timestamp: float  # s

# Safety check's answer for one action
@dataclass
class safety_result:
    approved: bool
    reason: str

# One entry in the mission diary (one loop step)
@dataclass
class step_log:
    step: int
    action: str             # what the LLM wrote, e.g. "move_forward(3)"
    safety: safety_result
    result: str             # what was sent back to the LLM
    drone_state: state      # where the drone was after this step

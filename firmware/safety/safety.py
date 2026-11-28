import math
import threading
import time

from common.data_types import safety_result


# Direction of each LLM move tool in our frame (x forward, y left, z up)
MOVES = {
    "move_forward": (1, 0, 0),
    "move_backward": (-1, 0, 0),
    "move_left": (0, 1, 0),
    "move_right": (0, -1, 0),
    "move_up": (0, 0, 1),
    "move_down": (0, 0, -1),
}


class Safety:

    def __init__(self, sensing, control, min_distance=0.4, margin=0.2, min_battery=20.0, rate=30):
        self.sensing = sensing            # Sensing object, safety reads its memory
        self.control = control            # Control object, safety can order stop
        self.min_distance = min_distance  # m, closer than this -> stop
        self.min_battery = min_battery    # %, below this -> land
        self.margin = margin              # m/s, slack before something counts as approaching
        self.rate = rate                  # Hz, watchdog loop speed
        self.running = False
        self.tripped = ""                 # reason of the active unsafe condition, "" when safe
        self.reason = ""                  # why the last stop happened (sent to the LLM)

    # Inputs

    def get_state(self):
        history = self.sensing.state_history
        return history[-1] if history else None  # latest drone state

    def get_view_history(self):
        return self.sensing.view_history

    # Drone speed (from the last two states)

    def drone_speed(self):
        h = self.sensing.state_history
        if len(h) < 2:
            return 0.0
        a, b = h[-2], h[-1]
        dt = b.timestamp - a.timestamp
        return math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) / dt if dt > 0 else 0.0

    # Check 0: a tracked object closing in faster than the drone is flying -> it is moving toward us

    def approaching(self):
        h = self.sensing.view_history
        if len(h) < 2:
            return []
        a, b = h[-2], h[-1]
        dt = b.timestamp - a.timestamp
        if dt <= 0:
            return []

        before = {o.track_id: o for o in a.objects if o.track_id >= 0}  # same object = same track_id
        limit = self.drone_speed() + self.margin
        return [o for o in b.objects
                if o.track_id in before and (before[o.track_id].distance - o.distance) / dt > limit]

    # Check 1: anything (any pixels) within min_distance

    def too_close(self):
        views = self.get_view_history()
        return bool(views) and views[-1].closest <= self.min_distance

    # Check 2: battery low

    def battery_low(self):
        s = self.get_state()
        return s is not None and s.battery < self.min_battery

    # Check 3: would this LLM action lead to check 0, 1 or 2?

    def check_action(self, name, args):
        if self.battery_low() and (name in MOVES or name in ("takeoff", "turn")):
            return safety_result(False, f"battery below {self.min_battery:.0f}%, only land is allowed")

        if name not in MOVES:
            return safety_result(True, "")  # turn, takeoff, land, sensing: not checked here

        if not self.get_view_history():
            return safety_result(False, "no camera data yet, can't confirm the path is clear")

        d = args[0] if args else 0.0
        dx = d * MOVES[name][0]  # forward part of the move (camera only sees forward)

        # Moving toward an object that is already approaching
        coming = self.approaching()
        if dx > 0 and coming:
            return safety_result(False, f"{coming[0].label} ahead is moving toward the drone")

        return safety_result(True, "")

    # Watchdog loop: runs checks 0, 1 and 2 in the background

    def watch(self):
        while self.running:
            coming = self.approaching()
            if self.battery_low():
                unsafe, reason, action = True, "battery low, landing", self.control.land
            elif self.too_close():
                unsafe, reason, action = True, "obstacle within the minimum distance", self.control.stop
            elif coming:
                unsafe, reason, action = True, f"{coming[0].label} is moving toward the drone", self.control.stop
            else:
                unsafe, reason, action = False, "", None

            # Act once when it becomes unsafe, so the LLM can still back away afterwards
            # (acts again if the reason changes, e.g. too close -> battery low)
            if unsafe and reason != self.tripped:
                action()
                self.reason = reason
            self.tripped = reason
            time.sleep(1 / self.rate)

    def start(self):
        self.running = True
        threading.Thread(target=self.watch, daemon=True).start()

    def stop_watching(self):
        self.running = False

import math


def wrap_angle(a):  # keep an angle in -pi..pi (rad)
    return (a + math.pi) % (2 * math.pi) - math.pi


class Control:

    def __init__(self, tolerance=0.1, yaw_tolerance=math.radians(5)):
        self.connection = None              # link to the simulator / real drone
        self.target = None                  # (north, east, down, yaw) the drone is flying to
        self.tolerance = tolerance          # m, close enough to count as arrived
        self.yaw_tolerance = yaw_tolerance  # rad

    # Drone connection (sim / real subclasses replace these)
    # Positions are NED (north, east, down) in meters, yaw in radians clockwise from north

    def get_position(self):
        return north, east, down, yaw

    def send_target(self, north, east, down, yaw):
        return ack

    def send_takeoff(self, height):
        return ack

    def send_land(self):
        return ack

    def send_velocity(self, v_north, v_east, v_down, yaw_rate):
        return ack

    def send_speed(self, speed):
        return ack

    # Frame conversion: our frame (x forward, y left, z up) -> NED

    def body_to_ned(self, dx, dy, dz, yaw):
        north = dx * math.cos(yaw) + dy * math.sin(yaw)
        east = dx * math.sin(yaw) - dy * math.cos(yaw)
        down = -dz
        return north, east, down

    # Flight

    def takeoff(self, height):
        n, e, d, yaw = self.get_position()
        self.target = (n, e, d - height, yaw)
        return self.send_takeoff(height)

    def land(self):
        self.target = None
        return self.send_land()

    def hover(self):
        self.target = self.get_position()  # target = where I am now -> stop
        return self.send_target(*self.target)

    # Movement (relative to the drone: x forward, y left, z up), meters

    def move(self, dx, dy, dz):
        n, e, d, yaw = self.get_position()
        dn, de, dd = self.body_to_ned(dx, dy, dz, yaw)
        self.target = (n + dn, e + de, d + dd, yaw)
        return self.send_target(*self.target)

    def move_forward(self, d):
        return self.move(d, 0, 0)

    def move_backward(self, d):
        return self.move(-d, 0, 0)

    def move_left(self, d):
        return self.move(0, d, 0)

    def move_right(self, d):
        return self.move(0, -d, 0)

    def move_up(self, d):
        return self.move(0, 0, d)

    def move_down(self, d):
        return self.move(0, 0, -d)

    # Rotation, radians (positive = turn left)

    def turn(self, angle):
        n, e, d, yaw = self.get_position()
        new_yaw = wrap_angle(yaw - angle)  # NED yaw is clockwise, so left = minus
        self.target = (n, e, d, new_yaw)
        return self.send_target(*self.target)

    # Speed

    def set_speed(self, speed):  # m/s, max speed used by move/turn
        return self.send_speed(speed)

    def set_velocity(self, vx, vy, vz, yaw_rate=0.0):  # m/s in our frame, yaw_rate rad/s (positive = left)
        self.target = None  # flying by velocity, not to a point
        n, e, d, yaw = self.get_position()
        vn, ve, vd = self.body_to_ned(vx, vy, vz, yaw)
        return self.send_velocity(vn, ve, vd, -yaw_rate)

    def stop(self):
        return self.set_velocity(0, 0, 0)

    # Non-blocking check: has the drone reached its target?

    def is_done(self):
        if self.target is None:
            return True
        n, e, d, yaw = self.get_position()
        tn, te, td, tyaw = self.target
        dist = math.dist((n, e, d), (tn, te, td))
        yaw_err = abs(wrap_angle(yaw - tyaw))
        return dist < self.tolerance and yaw_err < self.yaw_tolerance

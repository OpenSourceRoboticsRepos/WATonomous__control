"""Stand-in for the CARLA scenarios of the paper (not released): course, vehicle and metrics.

The course is digitised from Fig. 3 of arXiv 2209.09320. The vehicle is the kinematic bicycle of
eqs. 1-2 with the dimensions of config.yml (L = 5 m, centre of gravity in the middle).
"""
import math

import numpy as np
from shapely.geometry import Polygon

X0, Y0 = -60.0, -6.15      # start of the lane centre line
X1, Y1 = 24.6, -44.0       # end of the lane centre line
RADIUS = 8.0               # right turn
RIGHT, LEFT = 1.75, 5.25   # distance from the lane centre to the road bounds
EGO = (4.9, 1.86)
CAR = (4.5, 2.0)
OBSTACLES = ((-22.3, -5.6), (-11.0, -2.7), (1.7, -5.65))
WINDOW, BEHIND, MOVE = 50.0, 2.0, 5.0
VISIBLE = 40.0
WHEELBASE = 5.0

S1 = X1 - RADIUS - X0
S2 = S1 + RADIUS * math.pi / 2
LENGTH = S2 + (Y0 - RADIUS) - Y1


def straight_road():
    """Course of Fig. 6: a straight road, 15 m/s, one car ahead (lane centre y = -6.5, start x = -250)."""
    global X0, Y0, X1, Y1, S1, S2, LENGTH, WINDOW
    X0, Y0, WINDOW = -250.0, -6.5, 100.0
    S1, LENGTH = 300.0, 300.0
    S2 = S1 + RADIUS * math.pi / 2
    X1, Y1 = X0 + S1 + RADIUS, Y0 - RADIUS
    Grid.OX, Grid.W = X0 - 5.0, 1240


def centre(s):
    """Lane centre and heading at arc length s."""
    if s < S1:
        return X0 + s, Y0, 0.0
    if s < S2:
        a = (s - S1) / RADIUS
        return (X0 + S1 + RADIUS * math.sin(a), Y0 - RADIUS * (1 - math.cos(a)), -a)
    return X1, Y0 - RADIUS - (s - S2), -math.pi / 2


def project(x, y):
    """Arc length and signed lateral offset (left positive) of a point."""
    cands = []
    s = min(max(x - X0, 0.0), S1)
    cands.append((s, y - Y0, math.hypot(x - X0 - s, y - Y0)))
    cx, cy = X0 + S1, Y0 - RADIUS
    a = math.atan2(x - cx, y - cy)
    if 0 <= a <= math.pi / 2:
        r = math.hypot(x - cx, y - cy)
        cands.append((S1 + RADIUS * a, r - RADIUS, abs(r - RADIUS)))
    s = min(max(Y0 - RADIUS - y, 0.0), LENGTH - S2)
    cands.append((S2 + s, x - X1, math.hypot(x - X1, y - (Y0 - RADIUS - s))))
    return min(cands, key=lambda c: c[2])[:2]


def offset_line(s_values, d):
    pts = []
    for s in s_values:
        x, y, yaw = centre(s)
        pts.append((x - d * math.sin(yaw), y + d * math.cos(yaw)))
    return pts


def window(s):
    """Centre, left and right polylines of the local window for an ego at arc length s."""
    start = min(max(s - BEHIND, 0.0), LENGTH - WINDOW)
    grid = np.linspace(start, start + WINDOW, int(WINDOW) + 1)
    return offset_line(grid, 0.0), offset_line(grid, LEFT), offset_line(grid, -RIGHT)


def obstacles(course):
    """Course 0 is nominal; the others are jittered (x +-1 m, y +-0.2 m)."""
    if course == 0:
        return list(OBSTACLES)
    rng = np.random.RandomState(course)
    return [(x + rng.uniform(-1, 1), y + rng.uniform(-0.2, 0.2)) for x, y in OBSTACLES]


def box(x, y, yaw, size):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = size[0] / 2, size[1] / 2
    return Polygon([(x + c * a - s * b, y + s * a + c * b)
                    for a, b in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))])


class Grid:
    """Occupancy grid of the visible obstacles, in the odometry frame."""
    RES, OX, OY, W, H = 0.25, -65.0, -10.0, 420, 48

    @classmethod
    def data(cls, cars):
        gx = cls.OX + (np.arange(cls.W) + 0.5) * cls.RES
        gy = cls.OY + (np.arange(cls.H) + 0.5) * cls.RES
        occ = np.zeros((cls.H, cls.W), dtype=np.int8)
        for x, y in cars:
            inside = (np.abs(gx[None, :] - x) <= CAR[0] / 2) & (np.abs(gy[:, None] - y) <= CAR[1] / 2)
            occ[inside] = 100
        return occ.ravel().tolist()


class Vehicle:
    """Kinematic bicycle; optional first-order lags of acceleration and steering."""

    def __init__(self, lag_accel=0.0, lag_steer=0.0):
        self.x, self.y, self.yaw, self.v = X0 + 1.0, Y0, 0.0, 0.0
        self.accel = self.steer = 0.0
        self.lag_accel, self.lag_steer = lag_accel, lag_steer
        self.a_lon = self.a_lat = self.beta = 0.0

    def step(self, accel, steer, dt):
        steer = min(max(steer, -math.pi / 4), math.pi / 4)
        self.accel += (accel - self.accel) * (min(1.0, dt / self.lag_accel) if self.lag_accel else 1.0)
        self.steer += (steer - self.steer) * (min(1.0, dt / self.lag_steer) if self.lag_steer else 1.0)
        t = math.tan(self.steer)
        self.beta = math.atan2(t, 2.0)
        v_new = max(0.0, self.v + self.accel * dt)
        self.a_lon = (v_new - self.v) / dt
        v = 0.5 * (v_new + self.v)
        rate = v * math.cos(self.beta) * t / WHEELBASE
        mid = self.yaw + 0.5 * rate * dt + self.beta
        self.x += v * math.cos(mid) * dt
        self.y += v * math.sin(mid) * dt
        self.yaw += rate * dt
        self.v = v_new
        self.a_lat = v * rate


class Metrics:
    """Collects the state at 100 Hz and evaluates one run with the real rectangles."""

    def __init__(self, cars):
        self.boxes = [box(x, y, 0.0, CAR) for x, y in cars]
        self.rows = []
        self.clearance = math.inf
        self.still = 0.0

    def add(self, t, veh, accel, steer):
        ego = box(veh.x, veh.y, veh.yaw, EGO)
        for b in self.boxes:
            self.clearance = min(self.clearance, ego.distance(b))
        s, d = project(veh.x, veh.y)
        corner = [project(*p)[1] for p in list(ego.exterior.coords)[:4]]
        self.rows.append((t, veh.x, veh.y, veh.yaw, veh.v, accel, steer, veh.a_lon, veh.a_lat,
                          s, d, max(corner), min(corner)))
        self.still = self.still + 0.01 if veh.v < 0.05 and t > 2 else 0.0

    def finished(self):
        return self.clearance <= 0 or self.still > 4.0 or (self.still > 0.5 and self.at_goal())

    def at_goal(self):
        return self.rows[-1][9] > LENGTH - 0.25 * WINDOW

    def summary(self):
        a = np.array(self.rows)
        turn = (a[:, 9] > S1 - 5) & (a[:, 9] < S2 + 5)
        contact = bool(self.clearance <= 0)
        stopped = bool(self.still > 0.5 and self.at_goal())
        road_out = max(a[:, 10].max() - LEFT, -RIGHT - a[:, 10].min())
        return {
            "contact": contact, "stopped_at_goal": stopped,
            "off_road": bool(road_out > 0),
            "completed": bool(stopped and not contact and road_out <= 0),
            "clearance_m": None if math.isinf(self.clearance) else round(self.clearance, 3),
            "centre_beyond_bound_m": round(road_out, 3),
            "body_beyond_bound_m": round(max(a[:, 11].max() - LEFT, -RIGHT - a[:, 12].min()), 3),
            "max_lane_offset_m": round(np.abs(a[:, 10]).max(), 3),
            "max_speed": round(a[:, 4].max(), 3),
            "min_speed_turn": round(a[turn, 4].min(), 3) if turn.any() else None,
            "max_abs_cmd_accel": round(np.abs(a[:, 5]).max(), 3),
            "max_abs_lat_accel": round(np.abs(a[:, 8]).max(), 3),
            "time_s": round(a[-1, 0], 2), "end_s": round(a[-1, 9], 2),
            "end_xy": [round(a[-1, 1], 2), round(a[-1, 2], 2)],
        }

    def save(self, path):
        np.savetxt(path, np.array(self.rows), fmt="%.5f", delimiter=",", comments="",
                   header="t,x,y,yaw,v,cmd_accel,cmd_steer,a_lon,a_lat,s,d,corner_max_d,corner_min_d")

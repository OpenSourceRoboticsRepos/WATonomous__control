"""Closed loop of the unmodified upstream Controller, OccupancyCluster and SplineFinder classes with a
kinematic bicycle, in lockstep (no ROS master; time stands still while the solver works).

Criterion, fixed before the first run (paper: arXiv 2209.09320, Figs. 2-5):
C1 turn without obstacles: stops at the goal, MPCStats.err_lat <= 0.25 m, |cmd accel| <= 3.5,
   |lateral accel| <= 3.675 m/s^2, speed <= 8.3 m/s
C2 obstacle course: nominal and >= 80 % of the courses completed (no contact of the real rectangles,
   ego centre on the road, stopped at the goal)
C3 boundary constraint off: the ego centre leaves the road at least once, and more often than in C2
C4 exploration solver off: the nominal course fails and fewer courses are completed than in C2
"""
import argparse
import io
import json
import math
import os
import time

import numpy as np
import rospy
import yaml

import course as c

CONFIG = "/ws/src/feedback/mpc/config.yml"
SIM_DT, ODOM_DT = 0.002, 0.01


class Bus:
    """Replaces the ROS transport: messages are serialised and handed over in the same process."""

    def __init__(self):
        self.subs, self.last, self.timers = {}, {}, []

    def install(self):
        bus = self

        class Publisher:
            def __init__(self, topic, cls, **_):
                self.topic, self.cls = topic.lstrip("/"), cls

            def publish(self, msg):
                bus.send(self.topic, msg)

        def subscriber(topic, cls, callback, **_):
            bus.subs.setdefault(topic.lstrip("/"), []).append((cls, callback))

        def timer(_period, callback, **_):
            bus.timers.append(callback)

        rospy.Publisher, rospy.Subscriber, rospy.Timer = Publisher, subscriber, timer
        rospy.on_shutdown = lambda _: None

    def send(self, topic, msg):
        self.last[topic] = msg
        for cls, callback in self.subs.get(topic, []):
            buf = io.BytesIO()
            msg.serialize(buf)
            callback(cls().deserialize(buf.getvalue()))


class Recorder:
    """Passes calls on to the upstream ParallelSolver and notes time and IPOPT status."""

    def __init__(self, solver, wait_steps):
        self.inner, self.wait_steps = solver, wait_steps
        self.calls, self.age, self.taken = [], 0, 0

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def __call__(self, p):
        inner = self.inner
        if inner.proc_active and inner._exploring:
            self.age += 1
            if self.age >= self.wait_steps:
                inner.conn.poll(120)
        before = inner.explore_sol
        t0 = time.time()
        sol = inner(p)
        dt = time.time() - t0
        if not inner._exploring or before is not inner.explore_sol:
            self.age = 0
        fun = inner._online_solver._solvers[len(p.obs_x)].solver.func
        st = fun.stats()
        self.calls.append((dt, st["return_status"], int(st["iter_count"]), bool(st["success"]),
                           float(inner.online_sol["f"]), p.x0[4]))
        return sol


def run(cfg, cars, out, name, args, car_speed=0.0):
    """One simulated drive. Returns the metrics and the solver record."""
    from controller import Controller
    from spline import SplineFinder
    from utils import Config
    import messages as m

    bus = Bus()
    bus.install()
    rospy.rostime.set_rostime_initialized(True)
    clock = 1000.0
    rospy.rostime._set_rostime(rospy.Time.from_sec(clock))

    config = Config(cfg)
    SplineFinder(config)
    ctl = Controller(config)
    ctl.solver.proc_active = cfg["parallel"]["active"]
    rec = Recorder(ctl.solver, args.explore_steps)
    ctl.solver = rec
    veh = c.Vehicle(args.lag_accel, args.lag_steer)
    met = c.Metrics(cars)
    ref_at, seen, errs, pending = -1e9, None, [], None
    n_sub = int(round(ODOM_DT / SIM_DT))
    k = 0
    while k * ODOM_DT < args.limit:
        t = k * ODOM_DT
        s, _ = c.project(veh.x, veh.y)
        if s - ref_at >= c.MOVE:
            ref_at = s
            bus.send("path_planning/ref_line", m.reference(s))
        if car_speed and k % 10 == 0:              # the occupancy grid follows the car at 10 Hz
            cars = [(x + car_speed * 0.1, y) for x, y in cars] if k else cars
            met.boxes = [c.box(x, y, 0.0, c.CAR) for x, y in cars]
        vis = m.visible(veh, cars)
        if vis != seen:
            seen = vis
            bus.send("path_planning/filtered_occ", m.grid(vis))
        stamp = rospy.Time.from_sec(clock + t)
        rospy.rostime._set_rostime(stamp)
        bus.send("imu/data", m.imu(veh, stamp))
        old, n_calls = ctl.u, len(rec.calls)
        bus.send("navsat/odom", m.odom(veh, stamp))
        if len(rec.calls) > n_calls:
            errs.append(ctl.logger.stat_msg.err_lat)
            if args.latency > 0 and old is not None:   # the old plan stays in force meanwhile
                pending, ctl.u = (t + args.latency, ctl.u), old
        for i in range(n_sub):
            if pending and t + i * SIM_DT >= pending[0]:
                ctl.u, pending = pending[1], None
            rospy.rostime._set_rostime(rospy.Time.from_sec(clock + t + i * SIM_DT))
            for cb in bus.timers:
                cb(None)
            cmd = bus.last["mpc_output"]
            veh.step(cmd.accel, cmd.steer, SIM_DT)
        met.add(t + ODOM_DT, veh, cmd.accel, cmd.steer)
        k += 1
        if met.finished():
            break
    # A waiting exploration answer must be read before the upstream terminate()
    ctl.solver.inner.terminate()
    res = met.summary()
    times = np.array([r[0] for r in rec.calls])
    res.update({
        "max_err_lat_m": round(max(errs), 3), "mpc_steps": len(times),
        "solve_ms_median": round(1e3 * np.median(times), 1), "solve_ms_max": round(1e3 * times.max(), 1),
        "solves_over_250ms": int((times > 0.25).sum()),
        "ipopt_not_converged": int(sum(not r[3] for r in rec.calls)),
    })
    met.save(os.path.join(out, name + ".csv"))
    with open(os.path.join(out, name + "_solver.csv"), "w") as f:
        f.write("time_s,status,iterations,success,objective,speed_in\n")
        for r in rec.calls:
            f.write("%.4f,%s,%d,%d,%.6g,%.6f\n" % r)
    return res


def pure_pursuit(cars):
    """Baseline: lane following without obstacle avoidance."""
    veh, met = c.Vehicle(), c.Metrics(cars)
    for k in range(6000):
        s, _ = c.project(veh.x, veh.y)
        tx, ty, _ = c.centre(min(s + 4.0, c.LENGTH + 4.0))
        ang = math.atan2(ty - veh.y, tx - veh.x) - veh.yaw
        steer = math.atan2(2 * c.WHEELBASE * math.sin(ang), math.hypot(tx - veh.x, ty - veh.y))
        goal = math.sqrt(max(0.0, 2 * 3.0 * (c.LENGTH - 3.0 - s)))
        turn = 5.0 if c.S1 - 7 < s < c.S2 else 8.0
        accel = min(max(3.0 * (min(goal, turn) - veh.v), -3.5), 3.5)
        for _ in range(5):
            veh.step(accel, steer, SIM_DT)
        met.add((k + 1) * ODOM_DT, veh, accel, steer)
        if met.finished():
            break
    return met.summary()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--courses", type=int, default=10)
    ap.add_argument("--only", default="turn,full,no_boundary,no_parallel")
    ap.add_argument("--latency", type=float, default=0.0, help="solver delay in simulated seconds")
    ap.add_argument("--explore-steps", type=int, default=1, help="MPC steps until the exploration answer")
    ap.add_argument("--lag-accel", type=float, default=0.0)
    ap.add_argument("--lag-steer", type=float, default=0.0)
    ap.add_argument("--window", type=float, default=c.WINDOW, help="length of the reference window, m")
    ap.add_argument("--limit", type=float, default=45.0)
    args = ap.parse_args()
    c.WINDOW = args.window
    results = {}
    if args.only == "dynamic":
        return dynamic(args)
    for variant in args.only.split(","):
        results[variant] = []
        for n in range(1 if variant == "turn" else args.courses):
            with open(CONFIG) as f:
                cfg = yaml.safe_load(f)
            if variant == "no_boundary":
                cfg["boundary"]["strat"] = "none"
            if variant == "no_parallel":
                cfg["parallel"]["active"] = False
            cars = [] if variant == "turn" else c.obstacles(n)
            name = "%s_%d" % (variant, n)
            res = run(cfg, cars, args.out, name, args)
            results[variant].append(res)
            print("[demo]", name, json.dumps(res), flush=True)
    results["pure_pursuit"] = [pure_pursuit([]), pure_pursuit(c.obstacles(0))]
    print("[demo] baseline turn", json.dumps(results["pure_pursuit"][0]))
    print("[demo] baseline obstacles", json.dumps(results["pure_pursuit"][1]))
    with open(os.path.join(args.out, "results.json"), "w") as f:
        json.dump(results, f, indent=1)
    if set(("turn", "full", "no_boundary", "no_parallel")) <= set(results):
        verdict(results)


def dynamic(args):
    """Exploratory, not in the verdict: Fig. 6, car at 7.5 m/s. The released code keeps the obstacle still
    over the horizon; only the grid is refreshed."""
    c.straight_road()
    for gap in (10.0, 15.0, 20.0, 25.0, 30.0):
        with open(CONFIG) as f:
            cfg = yaml.safe_load(f)
        cfg["body"]["bounds"]["vel_u"] = cfg["body"]["desired_fwd_vel"] = 15
        args.limit = 16.0
        res = run(cfg, [(c.X0 + 1 + gap, c.Y0)], args.out, "dynamic_%d" % gap, args, 7.5)
        res["passed_car"] = bool(res["end_xy"][0] > c.X0 + 1 + gap + 7.5 * res["time_s"] + 5)
        print("[demo] dynamic, initial gap", gap, json.dumps(res), flush=True)


def verdict(r):
    turn, full, nob, nop = r["turn"][0], r["full"], r["no_boundary"], r["no_parallel"]

    def count(runs, key):
        return sum(bool(x[key]) for x in runs)

    c1 = (turn["completed"] and turn["max_err_lat_m"] <= 0.25 and turn["max_abs_cmd_accel"] <= 3.5 + 1e-3
          and turn["max_abs_lat_accel"] <= 3.5 * 1.05 and turn["max_speed"] <= 8.3)
    done = count(full, "completed")
    c2 = full[0]["completed"] and done >= 0.8 * len(full)
    c3 = count(nob, "off_road") >= 1 and count(nob, "off_road") > count(full, "off_road")
    c4 = not nop[0]["completed"] and count(nop, "completed") < done
    n = len(full)
    print("[demo] C1 turn: err_lat %.3f m, lateral accel %.2f, speed %.2f -> %s" % (
        turn["max_err_lat_m"], turn["max_abs_lat_accel"], turn["max_speed"], "PASS" if c1 else "FAIL"))
    print("[demo] C2 obstacles: %d/%d completed, %d contacts -> %s" % (
        done, n, count(full, "contact"), "PASS" if c2 else "FAIL"))
    print("[demo] C3 no boundary: off road %d/%d (with boundary %d/%d) -> %s" % (
        count(nob, "off_road"), n, count(full, "off_road"), n, "PASS" if c3 else "FAIL"))
    print("[demo] C4 no exploration solver: %d/%d completed -> %s" % (
        count(nop, "completed"), n, "PASS" if c4 else "FAIL"))
    print("[demo] RESULT:", "PASS" if c1 and c2 and c3 and c4 else "FAIL")


if __name__ == "__main__":
    main()

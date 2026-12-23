"""The stand-in simulator as a real-time ROS node for the upstream mpc.launch (wall-clock time)."""
import argparse
import json
import os

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from path_planning_msgs.msg import MPCOutput, ReferenceLine, ReferenceSpline
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from visualization_msgs.msg import Marker

import course as c
import messages as m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--course", type=int, default=0, help="-1: turn without obstacles")
    ap.add_argument("--limit", type=float, default=60.0)
    ap.add_argument("--visible", type=float, default=c.VISIBLE, help="range at which cars appear, m")
    ap.add_argument("--cell", type=float, default=c.Grid.RES, help="cell size of the occupancy grid, m")
    args = ap.parse_args()
    c.Grid.W, c.Grid.H = [int(n * c.Grid.RES / args.cell) for n in (c.Grid.W, c.Grid.H)]
    c.Grid.RES = args.cell
    c.VISIBLE = args.visible
    rospy.init_node("stand_in_sim")
    cmd, times = MPCOutput(), []

    def on_cmd(msg):
        cmd.accel, cmd.steer = msg.accel, msg.steer

    rospy.Subscriber("mpc_output", MPCOutput, on_cmd, queue_size=1)
    rospy.Subscriber("/path_planning/mpc/solution_time_viz", Float32, lambda x: times.append(x.data))
    grids, delays = {}, {}      # time from a new grid to its ellipses in the controller

    def on_marker(msg):
        n = msg.id + 1
        if msg.ns.startswith("mpc_obs") and n in grids and n not in delays:
            delays[n] = round(rospy.get_time() - grids[n], 2)

    rospy.Subscriber("mpc_markers", Marker, on_marker)
    pubs = {
        "odom": rospy.Publisher("/navsat/odom", Odometry, queue_size=1),
        "imu": rospy.Publisher("/imu/data", Imu, queue_size=1),
        "ref": rospy.Publisher("/path_planning/ref_line", ReferenceLine, queue_size=1),
        "occ": rospy.Publisher("/path_planning/filtered_occ", OccupancyGrid, queue_size=1),
    }
    while pubs["odom"].get_num_connections() < 1 or pubs["ref"].get_num_connections() < 1:
        rospy.sleep(0.5)
    cars = [] if args.course < 0 else c.obstacles(args.course)
    veh, met = c.Vehicle(), c.Metrics(cars)
    splines = []
    rospy.Subscriber("/path_planning/mpc/reference", ReferenceSpline, splines.append)
    while not splines and not rospy.is_shutdown():    # the first messages may precede the connections
        pubs["ref"].publish(m.reference(0.0))
        pubs["occ"].publish(m.grid(m.visible(veh, cars)))
        rospy.sleep(1.0)
    rate, ref_at, seen, t, late = rospy.Rate(100), 0.0, None, 0.0, 0
    start = last = rospy.get_time()
    while t < args.limit and not rospy.is_shutdown():
        s, _ = c.project(veh.x, veh.y)
        if s - ref_at >= c.MOVE:
            ref_at = s
            pubs["ref"].publish(m.reference(s))
        vis = m.visible(veh, cars)
        if vis != seen:
            seen = vis
            pubs["occ"].publish(m.grid(vis))
            grids.setdefault(len(vis), rospy.get_time())
        now = rospy.get_time()
        dt = max(now - last, 1e-4)
        late += dt > 0.05
        last, t = now, now - start
        for _ in range(5):
            veh.step(cmd.accel, cmd.steer, dt / 5)
        pubs["imu"].publish(m.imu(veh, m.now()))
        pubs["odom"].publish(m.odom(veh, m.now()))
        met.add(t, veh, cmd.accel, cmd.steer)
        if met.finished():
            break
        rate.sleep()
    res = met.summary()
    ts = np.array(times) if times else np.array([np.nan])
    res.update({"solves": len(times), "react_ms_median": round(1e3 * np.median(ts), 1),
                "react_ms_max": round(1e3 * ts.max(), 1), "react_over_250ms": int((ts > 0.25).sum()),
                "grid_to_ellipse_s": delays, "sim_steps_over_50ms": int(late)})
    name = "live_%d" % args.course
    met.save(os.path.join(args.out, name + ".csv"))
    print("[live]", name, json.dumps(res))


if __name__ == "__main__":
    main()

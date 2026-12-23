"""ROS messages shared by the lockstep and the live runs."""
import math

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from path_planning_msgs.msg import ReferenceLine
from sensor_msgs.msg import Imu

import course as c


def odom(veh, stamp):
    m = Odometry()
    m.header.stamp, m.header.frame_id = stamp, "odom"
    m.pose.pose.position.x, m.pose.pose.position.y = veh.x, veh.y
    m.pose.pose.orientation.z = math.sin(veh.yaw / 2)
    m.pose.pose.orientation.w = math.cos(veh.yaw / 2)
    m.twist.twist.linear.x = veh.v * math.cos(veh.beta)
    m.twist.twist.linear.y = veh.v * math.sin(veh.beta)
    return m


def imu(veh, stamp):
    m = Imu()
    m.header.stamp = stamp
    m.linear_acceleration.x, m.linear_acceleration.y = veh.a_lon, veh.a_lat
    return m


def reference(s):
    m = ReferenceLine()
    lines = c.window(s)
    m.ref_line, m.left_bound, m.right_bound = [[Point(x, y, 0) for x, y in ln] for ln in lines]
    return m


def grid(cars):
    m = OccupancyGrid()
    m.header.frame_id = "odom"
    m.info.resolution, m.info.width, m.info.height = c.Grid.RES, c.Grid.W, c.Grid.H
    m.info.origin.position.x, m.info.origin.position.y = c.Grid.OX, c.Grid.OY
    m.info.origin.orientation.w = 1.0
    m.data = c.Grid.data(cars)
    return m


def visible(veh, cars):
    return [k for k in cars if math.hypot(k[0] - veh.x, k[1] - veh.y) < c.VISIBLE]


def now():
    return rospy.Time.now()

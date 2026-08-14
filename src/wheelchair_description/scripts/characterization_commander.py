#!/usr/bin/env python3
"""
characterization_commander.py
=============================
Drives the wheelchair through a fixed, repeatable sequence of velocity
commands and logs, at a steady rate:

    commanded velocity  (what we ask for)
    /odom               (what the diff-drive plugin reports)
    /ground_truth/state (what the chair actually did, from Gazebo physics)

Output is a single CSV per run. Feed that CSV to analyze_run.py.

WHY RUN THIS AGAINST gazebo_world.launch ONLY
----------------------------------------------
For plant characterisation you want NOTHING else fighting for /cmd_vel.
Do not launch twist_mux / move_base / safety_node during a characterisation
run. Launch just the world + robot + ground_truth plugin (see
launch/characterize.launch) so this node is the sole publisher on /cmd_vel.

USAGE
-----
    rosrun wheelchair_description characterization_commander.py \
        _out:=/home/kiki/runs/large_room_baseline.csv \
        _tag:=large_room_baseline

PARAMS (all optional)
    ~out   : output csv path      (default ./characterization.csv)
    ~tag   : label written into every row (world + config name)
    ~rate  : logging rate in Hz   (default 50)
"""

import csv
import math
import os
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw_from_quat(q):
    # yaw only (planar robot)
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class Commander:
    def __init__(self):
        self.out = rospy.get_param("~out", "characterization.csv")
        self.tag = rospy.get_param("~tag", "run")
        self.rate_hz = float(rospy.get_param("~rate", 50.0))

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.odom = None
        self.gt = None
        rospy.Subscriber("/odom", Odometry, self._odom_cb)
        rospy.Subscriber("/ground_truth/state", Odometry, self._gt_cb)

        self.cur_vx = 0.0
        self.cur_wz = 0.0
        self.phase = "init"

        # ----- THE TEST MATRIX -------------------------------------------
        # Each entry: (phase_label, vx, wz, duration_s)
        # Edit freely; analyze_run.py keys off the label prefix
        # (lin_ / ang_ / circle_ / spin_ / settle).
        self.plan = []
        self.plan.append(("settle", 0.0, 0.0, 2.0))

        # 1) Linear velocity steps (forward). Reveals steady-state error,
        #    rise time, overshoot, whether the plant even reaches target.
        for v in [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]:
            self.plan.append((f"lin_{v:.2f}", v, 0.0, 6.0))
            self.plan.append(("settle", 0.0, 0.0, 3.0))

        # 2) Angular velocity steps (in place). Yaw-rate tracking.
        for w in [0.2, 0.4, 0.6, 0.8]:
            self.plan.append((f"ang_{w:.2f}", 0.0, w, 5.0))
            self.plan.append(("settle", 0.0, 0.0, 3.0))

        # 3) Turning circles at fixed v: nominal radius r = v / w.
        #    Run long enough for ~1.2 full circles: T = 2*pi/w.
        for (v, w) in [(0.3, 0.30), (0.3, 0.50), (0.3, 0.75), (0.2, 0.50)]:
            r = v / w
            dur = 1.2 * (2.0 * math.pi / w)
            self.plan.append((f"circle_v{v:.2f}_w{w:.2f}_r{r:.2f}", v, w, dur))
            self.plan.append(("settle", 0.0, 0.0, 3.0))

        # 4) In-place rotation, two full revolutions. Pure spin symmetry.
        self.plan.append(("spin_0.50", 0.0, 0.5, 2.0 * (2.0 * math.pi / 0.5)))
        self.plan.append(("settle", 0.0, 0.0, 2.0))

        self.rows = []
        rospy.loginfo("Commander ready. Waiting for /odom and /ground_truth/state ...")

    def _odom_cb(self, msg):
        self.odom = msg

    def _gt_cb(self, msg):
        self.gt = msg

    def _record(self):
        t = rospy.get_time()
        ox = oy = oyaw = ovx = owz = float("nan")
        gx = gy = gyaw = gvx = gwz = float("nan")
        if self.odom:
            p = self.odom.pose.pose
            ox, oy = p.position.x, p.position.y
            oyaw = yaw_from_quat(p.orientation)
            ovx = self.odom.twist.twist.linear.x
            owz = self.odom.twist.twist.angular.z
        if self.gt:
            p = self.gt.pose.pose
            gx, gy = p.position.x, p.position.y
            gyaw = yaw_from_quat(p.orientation)
            gvx = self.gt.twist.twist.linear.x
            gwz = self.gt.twist.twist.angular.z
        self.rows.append([t, self.tag, self.phase,
                          self.cur_vx, self.cur_wz,
                          ovx, owz, ox, oy, oyaw,
                          gvx, gwz, gx, gy, gyaw])

    def run(self):
        # wait for both feeds so t=0 has real data
        while not rospy.is_shutdown() and (self.odom is None or self.gt is None):
            rospy.sleep(0.1)
        if self.gt is None:
            rospy.logwarn("No /ground_truth/state - did you add ground_truth.xacro?")

        rate = rospy.Rate(self.rate_hz)
        t0 = rospy.get_time()
        for (label, vx, wz, dur) in self.plan:
            self.phase = label
            self.cur_vx, self.cur_wz = vx, wz
            rospy.loginfo(f"[{rospy.get_time()-t0:6.1f}s] phase={label} vx={vx} wz={wz} dur={dur}")
            t_end = rospy.get_time() + dur
            while not rospy.is_shutdown() and rospy.get_time() < t_end:
                cmd = Twist()
                cmd.linear.x = vx
                cmd.angular.z = wz
                self.cmd_pub.publish(cmd)
                self._record()
                rate.sleep()

        # ensure we leave it stopped
        self.cmd_pub.publish(Twist())
        self._write()

    def _write(self):
        d = os.path.dirname(os.path.abspath(self.out))
        if d and not os.path.isdir(d):
            os.makedirs(d)
        with open(self.out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "tag", "phase",
                        "cmd_vx", "cmd_wz",
                        "odom_vx", "odom_wz", "odom_x", "odom_y", "odom_yaw",
                        "gt_vx", "gt_wz", "gt_x", "gt_y", "gt_yaw"])
            w.writerows(self.rows)
        rospy.loginfo(f"Wrote {len(self.rows)} rows to {self.out}")


if __name__ == "__main__":
    rospy.init_node("characterization_commander")
    Commander().run()

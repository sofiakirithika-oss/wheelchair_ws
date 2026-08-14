#!/usr/bin/env python3
"""Physics characterisation for the realistic wheelchair model.
Drives velocity steps on /cmd_vel_out, logs commanded vs /odom (and
/ground_truth/state if present), measures tracking error + heading drift."""
import sys, os, csv, math, numpy as np, rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
outdir = sys.argv[1] if len(sys.argv) > 1 else "/tmp/realistic_physics"
os.makedirs(outdir, exist_ok=True)
CMD_TOPIC = "/cmd_vel_out"
state = {"ovx":0.0,"owz":0.0,"gx":None,"gy":None,"gyaw":None}
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def odom_cb(m): state["ovx"]=m.twist.twist.linear.x; state["owz"]=m.twist.twist.angular.z
def gt_cb(m):
    state["gx"]=m.pose.pose.position.x; state["gy"]=m.pose.pose.position.y; state["gyaw"]=yaw(m.pose.pose.orientation)
rospy.init_node("physics_probe_realistic")
rospy.Subscriber("/odom", Odometry, odom_cb)
rospy.Subscriber("/ground_truth/state", Odometry, gt_cb)
cmd = rospy.Publisher(CMD_TOPIC, Twist, queue_size=1); rospy.sleep(2.0)
has_gt = state["gx"] is not None
rospy.loginfo("ground truth %s", "available" if has_gt else "NOT found (odom only)")
cols=["t","phase","cmd_vx","cmd_wz","odom_vx","odom_wz","gt_x","gt_y","gt_yaw"]; rows=[]
def drive(phase,vx,wz,dur,hz=50):
    r=rospy.Rate(hz); t0=rospy.get_time()
    while not rospy.is_shutdown() and rospy.get_time()-t0<dur:
        t=Twist(); t.linear.x=vx; t.angular.z=wz; cmd.publish(t)
        rows.append([rospy.get_time(),phase,vx,wz,state["ovx"],state["owz"],
                     state["gx"] if state["gx"] is not None else float("nan"),
                     state["gy"] if state["gy"] is not None else float("nan"),
                     state["gyaw"] if state["gyaw"] is not None else float("nan")])
        r.sleep()
PLAN=[("settle",0,0,1.0)]
for vx in (0.1,0.2,0.3,0.4): PLAN+=[(f"lin_{vx}",vx,0,4.0),("stop",0,0,1.5)]
for wz in (0.2,0.4,0.6):     PLAN+=[(f"ang_{wz}",0,wz,4.0),("stop",0,0,1.5)]
PLAN+=[("veer_straight",0.2,0,6.0),("stop",0,0,1.0)]
for p in PLAN: drive(*p)
cmd.publish(Twist())
csvp=os.path.join(outdir,"physics_log.csv")
with open(csvp,"w",newline="") as f:
    w=csv.writer(f); w.writerow(cols); w.writerows(rows)
A=np.array([[r[i] if i>=2 else np.nan for i in range(len(cols))] for r in rows],dtype=float)
def sub(phase):
    idx=[k for k,r in enumerate(rows) if r[1]==phase]; return A[idx] if idx else None
lines=["# Realistic model - physics results","",
    f"Ground truth: {'yes' if has_gt else 'NO (odom only)'} | cmd topic: {CMD_TOPIC}","",
    "## Velocity tracking (last 2 s of each phase)","",
    "| phase | commanded | achieved | error % |","|---|---|---|---|"]
for vx in (0.1,0.2,0.3,0.4):
    a=sub(f"lin_{vx}")
    if a is None: continue
    s=a[int(len(a)*0.5):]; ach=np.nanmean(s[:,cols.index("odom_vx")]); err=100*abs(ach-vx)/vx
    lines.append(f"| lin {vx} | {vx:.2f} | {ach:.3f} | {err:.1f} |")
for wz in (0.2,0.4,0.6):
    a=sub(f"ang_{wz}")
    if a is None: continue
    s=a[int(len(a)*0.5):]; ach=np.nanmean(s[:,cols.index("odom_wz")]); err=100*abs(ach-wz)/wz
    lines.append(f"| ang {wz} | {wz:.2f} | {ach:.3f} | {err:.1f} |")
a=sub("veer_straight"); veer="(no ground truth - cannot measure drift)"
if a is not None and has_gt:
    dyaw=math.degrees(a[-1,cols.index("gt_yaw")]-a[0,cols.index("gt_yaw")])
    dy=a[-1,cols.index("gt_y")]-a[0,cols.index("gt_y")]
    veer=f"heading drift {dyaw:+.1f} deg, lateral {dy:+.3f} m over 6 s straight"
lines+=["","## Heading-drift (mu2 asymmetry) test","",veer]
open(os.path.join(outdir,"physics_results.md"),"w").write("\n".join(lines)+"\n")
print("\n".join(lines)); print("\nwrote",csvp)
try:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    t=A[:,cols.index("t")]-A[0,cols.index("t")]
    fig,ax=plt.subplots(2,1,figsize=(11,7),sharex=True)
    ax[0].plot(t,A[:,cols.index("cmd_vx")],label="cmd vx"); ax[0].plot(t,A[:,cols.index("odom_vx")],label="odom vx")
    ax[0].set_ylabel("vx (m/s)"); ax[0].legend(); ax[0].grid(alpha=0.3)
    ax[1].plot(t,A[:,cols.index("cmd_wz")],label="cmd wz"); ax[1].plot(t,A[:,cols.index("odom_wz")],label="odom wz")
    ax[1].set_ylabel("wz (rad/s)"); ax[1].set_xlabel("time (s)"); ax[1].legend(); ax[1].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(outdir,"velocity_tracking.png"),dpi=130); print("wrote plot")
except Exception as e: print("plot skipped:",e)

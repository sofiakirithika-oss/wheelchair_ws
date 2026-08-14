#!/usr/bin/env python3
import sys, os, numpy as np, rospy
from sensor_msgs.msg import LaserScan, Range
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt

outdir = sys.argv[1] if len(sys.argv)>1 else "/tmp/sensors"
os.makedirs(outdir, exist_ok=True)
rospy.init_node("sensor_capture")

scans=[]; tof={n:[] for n in ["rear_left","rear_right","back_left","back_right"]}
def scan_cb(m): scans.append(m)
def mk(n):
    def cb(m): tof[n].append(m.range)
    return cb
rospy.Subscriber("/scan", LaserScan, scan_cb)
for n in tof: rospy.Subscriber(f"/tof/{n}", Range, mk(n))

rospy.loginfo("collecting 5 s of stationary sensor data...")
rospy.sleep(5.0)

# ---------- LiDAR ----------
if not scans:
    rospy.logerr("no /scan received"); sys.exit(1)
s=scans[-1]
r=np.array(s.ranges); ang=s.angle_min+np.arange(len(r))*s.angle_increment
valid=np.isfinite(r)&(r>s.range_min)&(r<s.range_max)
below=np.isfinite(r)&(r<=s.range_min*1.05)          # at/inside min range = blocked
noret=~np.isfinite(r)|(r>=s.range_max)              # no return
cov=100*valid.sum()/len(r)
lines=["# Realistic model - LIVE stationary sensor capture (Gazebo)","",
 "## LiDAR",f"- total beams: {len(r)}",
 f"- FOV: {np.degrees(s.angle_max-s.angle_min):.0f} deg, resolution {np.degrees(s.angle_increment):.3f} deg/beam",
 f"- range: {s.range_min:.2f} - {s.range_max:.1f} m",
 f"- **valid returns (usable): {cov:.1f}%**",
 f"- blocked/inside-min-range: {100*below.sum()/len(r):.1f}%",
 f"- no-return (max range): {100*noret.sum()/len(r):.1f}%",
 f"- mean valid range: {np.nanmean(r[valid]):.2f} m","",
 "## ToF (should read real distance if clear; ~min if self-occluded)"]
for n in tof:
    a=np.array(tof[n])
    if len(a)==0: lines.append(f"- {n}: NO DATA"); continue
    lines.append(f"- {n}: mean {a.mean():.3f} m, min {a.min():.3f}, max {a.max():.3f}  ({len(a)} samples)")
open(os.path.join(outdir,"sensor_results.md"),"w").write("\n".join(lines)+"\n")
print("\n".join(lines))

# ---------- plots ----------
# polar LiDAR
fig=plt.figure(figsize=(7,7)); axp=fig.add_subplot(111,projection='polar')
rp=np.where(valid,r,s.range_max)
axp.scatter(ang[valid],r[valid],s=4,c='tab:green',label='valid')
axp.scatter(ang[below],np.full(below.sum(),s.range_min),s=6,c='tab:red',label='blocked')
axp.set_theta_zero_location('N'); axp.set_theta_direction(-1)
axp.set_title(f"LiDAR live scan - {cov:.1f}% usable"); axp.legend(loc='lower right')
fig.tight_layout(); fig.savefig(os.path.join(outdir,"lidar_live_polar.png"),dpi=130)

# ToF bar
fig2,ax2=plt.subplots(figsize=(7,4))
names=list(tof); means=[np.mean(tof[n]) if tof[n] else 0 for n in names]
bars=ax2.bar(names, means, color=['tab:red' if m<0.1 else 'tab:green' for m in means])
ax2.axhline(0.25,ls='--',c='k',label='0.25 m safety threshold')
ax2.set_ylabel('reported range (m)'); ax2.set_title('ToF stationary readings'); ax2.legend()
for b,m in zip(bars,means): ax2.text(b.get_x()+b.get_width()/2,m+0.01,f"{m:.3f}",ha='center',fontsize=8)
fig2.tight_layout(); fig2.savefig(os.path.join(outdir,"tof_live.png"),dpi=130)
print("\nwrote plots to", outdir)

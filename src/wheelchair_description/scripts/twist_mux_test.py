#!/usr/bin/env python3
import sys, os, time, numpy as np, rospy
from geometry_msgs.msg import Twist
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt

outdir = sys.argv[1] if len(sys.argv)>1 else "/tmp/tmux"
os.makedirs(outdir, exist_ok=True)
rospy.init_node("twist_mux_test")

# publishers on the three input topics (must match twist_mux.yaml)
pub_safe = rospy.Publisher("/safety/cmd_vel", Twist, queue_size=1)
pub_joy  = rospy.Publisher("/joy/cmd_vel",    Twist, queue_size=1)
pub_nav  = rospy.Publisher("/nav/cmd_vel",    Twist, queue_size=1)

out=[]  # (t, vx, wz)
def out_cb(m): out.append((rospy.get_time(), m.linear.x, m.angular.z))
rospy.Subscriber("/cmd_vel_out", Twist, out_cb)
rospy.sleep(1.0)

def mk(vx,wz):
    t=Twist(); t.linear.x=vx; t.angular.z=wz; return t
# distinguishable signatures
NAV=mk(0.10,0.00); JOY=mk(0.20,0.50); SAFE=mk(0.00,0.00)

log=[]
def phase(name, dur, safe=False, joy=False, nav=False):
    t0=rospy.get_time()
    r=rospy.Rate(20)
    while not rospy.is_shutdown() and rospy.get_time()-t0<dur:
        if safe: pub_safe.publish(SAFE)
        if joy:  pub_joy.publish(JOY)
        if nav:  pub_nav.publish(NAV)
        r.sleep()
    log.append((name, rospy.get_time()))

# 6-phase sequence: add in priority order, then withdraw
phase("1 nav only",        3, nav=True)
phase("2 +joystick",       3, nav=True, joy=True)
phase("3 +safety",         3, nav=True, joy=True, safe=True)
phase("4 -safety",         3, nav=True, joy=True)
phase("5 -joystick",       3, nav=True)
phase("6 -all",            3)
rospy.sleep(0.5)

# ---------- analyse ----------
A=np.array([(t,vx,wz) for (t,vx,wz) in out]) if out else np.zeros((0,3))
def winner(vx,wz):
    if abs(vx-0.20)<0.02 and abs(wz-0.50)<0.05: return "joystick"
    if abs(vx-0.10)<0.02 and abs(wz)<0.02:       return "navigation"
    if abs(vx)<0.02 and abs(wz)<0.02:            return "safety/none"
    return "?"
lines=["# Realistic model - twist_mux arbitration analysis","",
 "Priority: safety_stop(100) > joystick(90) > navigation(10), timeout 0.5 s","",
 "| phase | expected winner | observed | result |","|---|---|---|---|"]
expected={"1 nav only":"navigation","2 +joystick":"joystick","3 +safety":"safety/none",
          "4 -safety":"joystick","5 -joystick":"navigation","6 -all":"silent"}
bounds=[(0,log[0][1])]+[ (log[i-1][1],log[i][1]) for i in range(1,len(log)) ]
allpass=True
for (name,tend),(t0,t1) in zip(log,bounds):
    seg=A[(A[:,0]>=t0+0.8)&(A[:,0]<=t1)] if len(A) else []
    if name=="6 -all":
        obs="silent" if len(seg)==0 or np.all(np.abs(seg[:,1:])<0.02) else "output continues"
    elif len(seg)==0:
        obs="silent"
    else:
        obs=winner(seg[-1,1],seg[-1,2])
    ok = (obs==expected[name]) or (expected[name]=="safety/none" and obs=="safety/none")
    allpass &= ok
    lines.append(f"| {name} | {expected[name]} | {obs} | {'PASS' if ok else 'FAIL'} |")
lines+=["",f"**Overall: {'ALL PASS' if allpass else 'CHECK FAILURES'}**"]
open(os.path.join(outdir,"twist_mux_results.md"),"w").write("\n".join(lines)+"\n")
print("\n".join(lines))

# timeline plot
if len(A):
    t=A[:,0]-A[0,0]
    fig,ax=plt.subplots(figsize=(11,4))
    ax.plot(t,A[:,1],label="out linear.x")
    ax.plot(t,A[:,2],label="out angular.z")
    for name,tend in log: ax.axvline(tend-A[0,0],color='0.7',ls='--',lw=0.8)
    ax.set_xlabel("time (s)"); ax.set_ylabel("cmd_vel_out"); ax.legend(); ax.grid(alpha=0.3)
    ax.set_title("twist_mux arbitration - winning command over 6 phases")
    fig.tight_layout(); fig.savefig(os.path.join(outdir,"twist_mux_timeline.png"),dpi=130)
    print("\nwrote timeline plot")

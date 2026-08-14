# Simulation Characterisation & Sensor-Placement Study — Methodology

This folder turns your existing Gazebo model into a **quantitatively
characterised digital twin** and runs the rigorous analysis your supervisor
asked for. It answers three questions:

1. **Velocity & turning fidelity** — for a commanded velocity or turn, what
   does the chair *actually* do, and how does that vary across worlds?
2. **Localisation ("where it is")** — how far does the reported pose drift
   from the true pose?
3. **Sensor placement** — how do mapping, coverage and safety metrics change
   when the LiDAR and ToF sensors move?

Everything is measured against **ground truth** taken straight from Gazebo's
physics, so the numbers are defensible rather than self-referential.

---

## 0. Two prerequisites before any number is trustworthy

**(a) Add the ground-truth publisher.** All metrics compare against the true
pose/twist. Copy `ground_truth.xacro` into `urdf/`, then in
`wheelchair.xacro` add the include next to the others and the call before
`</robot>`:

```xml
<xacro:include filename="$(find wheelchair_description)/urdf/ground_truth.xacro" />
...
<xacro:ground_truth_plugin body="base_link" update_rate="50.0" />
```

This publishes `/ground_truth/state` (nav_msgs/Odometry).

**(b) Decide what `/odom` means — this is a real methodological trap.**
Your `wheelchair_gazebo.xacro` sets:

```xml
<odometrySource>world</odometrySource>
```

With `world`, `/odom` is *copied from Gazebo's true pose*, so odometry drift
is **zero by construction** — you cannot study localisation error with this
setting, and claiming good odometry from it would be misleading. Run the
study in **two variants**:

| Variant | `odometrySource` | What it shows |
|---|---|---|
| Ideal kinematics | `world` | Upper bound: plant dynamics with perfect odom |
| Realistic | `encoder` | Wheel-odometry drift you'd see on the real chair |

The `encoder` variant integrates the wheel-joint velocities (the honest case).
Report both; the gap between them is itself a result.

---

## 1. Make it a real-world equivalent (measurement → model)

Update these from your physical measurements of the TDX SP2. All live in
`urdf/wheelchair.xacro` unless noted. After editing, **recompute the inertia**
(the macros do this automatically from mass + dimensions, so just get mass and
dimensions right).

| Measured quantity | xacro property | Current (estimate) |
|---|---|---|
| Drive-wheel radius | `drive_wheel_radius` | 0.178 m |
| Track / wheel separation | `drive_wheel_separation` | 0.56 m |
| Chassis L × W × H | `body_length/width/height` | 0.60 × 0.55 × 0.15 |
| Chassis mass (+ typical occupant, stated separately) | `body_mass` | 45 kg |
| Ground clearance | `ground_clearance` | 0.08 m |
| Caster radius / offsets | `caster_wheel_radius`, `caster_x_offset`, `caster_y_offset` | 0.06 / 0.24 / 0.235 |
| Drive-wheel longitudinal position (mid-wheel drive) | `drive_wheel_x_offset` | 0.0 |
| LiDAR mount (fwd, height) | `lidar_x`, `lidar_z` args | 0.18, 0.325 |
| ToF mounts | `tof_*` args | see sensors file |

Two dynamics parameters in `wheelchair_gazebo.xacro` are **not** cosmetic and
should be matched to the real chair once you can measure it:

- `wheelTorque` (currently **20 N·m**) and `wheelAcceleration` (**1.0**) — these
  cap how fast the model accelerates. With `body_mass` at a realistic
  occupied value they are likely the reason the plant saturates below high
  commanded speeds. Tune them so the simulated step-response acceleration
  matches a stopwatch/rosbag measurement of the real chair reaching, say,
  0.3 m/s.
- Note the distinction in the report: your **0.3 m/s cap is a chosen safety
  limit**, not the platform maximum (the TDX SP2's real top speed is far
  higher). State that explicitly so the low speeds aren't mistaken for a
  modelling error.

---

## 2. Metrics (what `analyze_run.py` computes)

**Linear / angular step response** (`lin_*`, `ang_*`, `spin_*`):
steady-state value and error (target − actual), steady-state error %,
10→90 % **rise time**, **overshoot %**, and **settling time** (±5 %). A `NaN`
rise time means the plant never reached 90 % of target — i.e. it **saturated**
(a genuine finding, not a bug).

**Turning circles** (`circle_*`): three radii are compared —
*nominal* (`v_cmd/ω_cmd`), *kinematic* (`|v|/|ω|` once settled) and
*geometric* (a least-squares circle fit to the true path). Divergence between
them exposes wheel slip and plugin acceleration limits.

**Odometry vs ground truth**: RMS of `‖odom_xy − gt_xy‖` over moving segments
(only meaningful in the `encoder` variant, per §0b).

---

## 3. Test matrix

Two dimensions, run by `run_matrix.sh`.

**Worlds** (already in `worlds/`): `test_room.world` (tight 6×5 m, 2
obstacles) and `large_room.world` (12×10 m, 3 obstacles). Add a **corridor**
and a **doorway** world for the mapping/navigation portion — they stress
localisation and clearance the open rooms don't.

**Command sequence** (in `characterization_commander.py`): forward steps at
0.1–0.6 m/s; in-place yaw steps at 0.2–0.8 rad/s; four turning circles
(nominal radii 1.0, 0.6, 0.4, 0.4 m); a two-revolution spin. Each is repeatable
and labelled, so runs are directly comparable across worlds and configs.

Report the same metric table per world; differences between worlds isolate
what is plant dynamics (world-invariant) versus surface/contact interaction.

---

## 4. Sensor-placement study

Because every mount offset is now a xacro arg (see `wheelchair_sensors.xacro`),
each configuration is a one-line override — **no file edits, no risk of
drift** between runs. `run_matrix.sh` ships six configs: `baseline`,
`lidar_low`, `lidar_high`, `tof_low`, `tof_side_back`, `tof_rear_wide`.

For each config, beyond the velocity/turn metrics, capture the
**perception/safety** outcomes (drive a fixed manual loop, or reuse SLAM/nav):

- **SLAM map quality** vs ground-truth layout: occupied-cell agreement, wall
  thickness/position error, and whether loop closure fires.
- **Coverage**: fraction of the room mapped on a fixed drive path.
- **Blind-spot detection rate**: place known low obstacles (below LiDAR plane)
  and rear approaches; count how many each ToF layout catches before the
  0.25 m safety stop.
- **False-stop rate**: safety stops with no real obstacle (e.g. a ToF clipping
  the chair's own footprint when moved inward).

This produces the quantitative *why* behind your sensor positions — the exact
"placing sensors in different positions to see the changes it gives" the
supervisor wants.

---

## 5. How to run

```bash
# one-time: place files
cp ground_truth.xacro wheelchair_sensors.xacro  <ws>/src/wheelchair_description/urdf/
cp characterization_commander.py analyze_run.py <ws>/src/wheelchair_description/scripts/
cp launch/characterize.launch                   <ws>/src/wheelchair_description/launch/
# edit wheelchair.xacro per §0(a); make scripts executable
chmod +x <ws>/src/.../scripts/characterization_commander.py

cd <ws> && catkin_make && source devel/setup.bash

# single run
roslaunch wheelchair_description characterize.launch \
    world:=$(rospack find wheelchair_description)/worlds/test_room.world
# (second terminal)
rosrun wheelchair_description characterization_commander.py \
    _out:=~/runs/test_room_baseline.csv _tag:=test_room_baseline
python3 .../scripts/analyze_run.py ~/runs/test_room_baseline.csv --outdir ~/runs/results/test_room_baseline

# full matrix
./run_matrix.sh
```

Record **Gazebo's real-time factor** for each run (printed in the Gazebo GUI /
`/gazebo` stats) — that is the direct evidence for the "real-time" framing.

---

## 6. What goes in the dissertation

- **Table**: per-world metric summary (`metrics_summary.md` pastes straight in).
- **Figures**: `velocity_tracking.png` (saturation/tracking), `turning_circles.png`.
- **Table**: nominal vs kinematic vs geometric turning radius.
- **Table**: sensor-config × perception/safety metrics.
- **Caveats to state plainly**: casters are modelled as fixed low-friction
  contacts (an approximation of free-rolling); `odometrySource` variant used;
  0.3 m/s is a safety cap not the platform limit; occupant mass assumption.

Stating these limitations *is* the rigour — it shows the model's validity
envelope rather than overclaiming.

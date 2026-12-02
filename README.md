# Autonomous Racing Robot — LiDAR-only Follow-the-Gap (ROS 2)

An autonomous mobile robot that drives a closed, Formula-style track at a target
speed of **5 m/s** using **only a 2D LiDAR**. No SLAM, no Nav2, no map, no
waypoints, no GPS and no ground-truth pose are used for driving: every command is
computed from the current scan.

* Framework: ROS 2 (developed for **Jazzy / Ubuntu 24.04**, Gazebo Harmonic)
* Language: Python (`rclpy` + `numpy`)
* Package: `racing_gap_follower` (`ament_python`)

---

## 1. Selected algorithm

**Disparity-extended Follow-the-Gap, pure-pursuit steering and a look-ahead speed policy.**

For each LiDAR scan the robot:

1. cleans the scan and keeps a forward field of view,
2. inflates every obstacle edge by the robot's half-width (so free space already includes the robot's own size),
3. smooths the ranges,
4. picks the centre of the widest, deepest free region as the target direction,
5. steers toward it with a pure-pursuit law,
6. sets the speed from two physical limits (braking distance and lateral acceleration),
7. publishes the command and starts over with the next scan.

### Flowchart

![Decision-making flowchart](docs/flowchart.png)

(Mermaid source: [`docs/flowchart.mmd`](docs/flowchart.mmd).)

---

## 2. How it works (step by step)

All logic lives in [`racing_gap_follower/algorithm.py`](racing_gap_follower/algorithm.py)
(numpy only, no ROS imports). The ROS node
[`gap_follower.py`](racing_gap_follower/gap_follower.py) is a thin wrapper around it.

### Step 1 — Pre-processing
* `+inf` (no return within range) → `max_range`; `NaN` → `max_range`; `-inf` (closer than the sensor minimum) → `0` (treated as an obstacle, the conservative choice).
* Ranges are clipped to `max_range` (10 m).
* Only beams inside `±fov_deg/2` (±100°) are used; the rest is behind the robot.

### Step 2 — Disparity extender (the robot's width)
Between neighbouring beams, a jump larger than `disparity_thresh` (0.6 m) marks the edge of an obstacle (a wall corner, for example). For every such edge, the *nearer* range is copied over the neighbouring beams that cover an angle of

```
Δθ = atan( (car_width/2 + safety_margin) / near_range )
```

so the robot never aims at a gap it physically cannot fit through, and never cuts a corner so closely that its body would touch the wall.

### Step 3 — Smoothing
A moving average (`smooth_window = 5` beams) removes single-beam noise.

### Step 4 — Target selection
Each beam gets the score `range − heading_penalty·|angle|`, a mild preference for going straight when several directions are equally open. The best beam is **not** used directly. Instead, the target is the **centre of the plateau**: the contiguous beams whose score is within 5 % of the best. This keeps the robot in the middle of a corridor or exit instead of hugging one edge, and removes jitter when many beams are equally far.

### Step 5 — Steering (pure pursuit)
With `α` the angle of the target and a speed-dependent look-ahead `L = min(0.35·v, target range)` (limited to 1.5 – 6 m):

```
curvature κ = 2·sin(α) / L          (clipped to ±max_curvature, then low-pass filtered)
```

* Differential drive (Gazebo): `linear.x = v`, `angular.z = v·κ`
* Ackermann (F1TENTH): `steering = atan(wheelbase·κ)`

### Step 6 — Speed policy
Three limits are computed and the smallest wins:

| Limit | Formula | Effect |
|---|---|---|
| Target | `v_max = 5 m/s` | cruise speed when everything is safe |
| Braking distance | `√(2·a_brake·(clearance − stop_margin))` | slows down *before* a wall or sharp turn |
| Lateral acceleration | `√(a_lat / |κ|)` | slows down in tight curves |

`clearance` is the distance to the first obstacle inside the **swept corridor** of the robot (its width, along the chosen direction), not just straight ahead. Speed is never below `v_min` (1.2 m/s). The speed drops **immediately** when needed, but **ramps up** at `max_accel` (4 m/s²).

### Step 7 — Safety
A watchdog publishes zero velocity if no scan arrives for 0.5 s, and also when the node shuts down.

---

## 3. Research questions

**1. How can a robot distinguish between occupied and free space using LiDAR?**
Each beam returns the distance to the first obstacle along a known angle. A finite range means an obstacle at that distance. A maximum range or `inf` means the whole ray is free. Free space is therefore the set of directions with a long range, and obstacle edges show up as sudden range jumps between neighbouring beams (disparities).

**2. How can the robot determine which direction is safest to travel?**
After inflating the obstacles by the robot's half-width, the safest direction is the centre of the widest, deepest region of free beams, with a small preference for going straight.

**3. Is driving toward the farthest detected point always a safe decision?**
No. (a) A single noisy or spurious long beam can win the arg-max. (b) A far point seen past a wall corner can lie on a straight line that grazes that corner. (c) In an open corridor many beams are about equally far, so the arg-max jumps from scan to scan and the robot oscillates. (d) The farthest point may be far to the side and cause an unnecessary swerve. The solution combines the disparity extender, smoothing, the plateau-centre rule and a heading penalty, and the speed policy checks the swept corridor separately.

**4. How can the robot consider its own physical width?**
Through `car_width/2 + safety_margin`, used in two places: the disparity extender widens every obstacle edge by `atan(half_width / range)`, and the clearance check only considers obstacles whose lateral distance from the travel direction is smaller than the half-width.

**5. How should the robot adjust its velocity when approaching a sharp turn?**
As the turn approaches, the forward clearance shrinks, which lowers the braking-distance limit, so the robot slows down early. Inside the turn, the curvature limit keeps the lateral acceleration bounded. After the turn the speed ramps back up toward 5 m/s.

**6. How can the robot navigate an unknown environment without building a map?**
The track itself provides the direction: the open space always lies along the track. The robot makes a local, reactive decision from the current scan only. The only state kept is the filtered curvature and the current speed.

**7. How does the robot continuously update its decisions while moving?**
Every incoming scan (`/scan` callback) runs the complete pipeline and publishes a new command, so the update rate equals the LiDAR rate. Steering is low-pass filtered for stability, and the watchdog stops the robot if data stops arriving.

---

## 4. Constraint compliance

| Constraint | Status |
|---|---|
| No SLAM | ✅ not used |
| No Nav2 | ✅ not used |
| No predefined map / waypoints | ✅ none |
| No GPS / ground-truth position for navigation | ✅ the node subscribes to `/scan` only |
| Decisions from real-time sensor data | ✅ one decision per scan |
| Works on different track layouts | ✅ no track-specific constants; validated on several generated layouts (section 6) |

---

## 5. Build and run

```bash
# 1) clone into a ROS 2 workspace
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <YOUR_REPO_URL> racing_gap_follower

# 2) build
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select racing_gap_follower
source install/setup.bash

# 3) start the simulation (your Gazebo world + robot), then run the controller
ros2 launch racing_gap_follower gap_follower.launch.py
```

The node subscribes to `/scan` (`sensor_msgs/LaserScan`) and publishes `/cmd_vel` (`geometry_msgs/Twist`). To match your simulation's topic names:

```bash
ros2 run racing_gap_follower gap_follower --ros-args \
  -p scan_topic:=/your/scan -p cmd_topic:=/your/cmd_vel -p car_width:=0.45
```

For an Ackermann robot (for example F1TENTH), set `output_mode: ackermann` and `cmd_topic: /drive`.

**Before the first run**, in [`config/params.yaml`](config/params.yaml):
* set `car_width` to the real width of your robot (from the URDF/SDF),
* make sure the robot's drive plugin allows 5 m/s (maximum linear velocity and acceleration limits),
* make sure the LiDAR is bridged to ROS 2 (`ros_gz_bridge`) and `use_sim_time` is `true` in simulation.

### Main parameters

| Parameter | Default | Meaning |
|---|---|---|
| `v_max` | 5.0 m/s | target speed |
| `v_min` | 1.2 m/s | lowest speed in tight spots |
| `car_width` / `safety_margin` | 0.50 / 0.15 m | robot width and extra clearance |
| `max_range`, `fov_deg` | 10 m, 200° | LiDAR range clip and forward field of view |
| `disparity_thresh` | 0.6 m | range jump that counts as an obstacle edge |
| `lookahead_gain`, `lookahead_min/max` | 0.35 s, 1.5 / 6 m | pure-pursuit look-ahead = gain × speed, limited to this range and to the target range |
| `brake_decel` | 6 m/s² | deceleration assumed by the speed policy |
| `lat_accel` | 8 m/s² | allowed lateral acceleration in curves |
| `stop_margin` | 0.45 m | clearance always kept in front |
| `max_accel` | 4 m/s² | speed ramp-up limit |

**Tuning tips.** If the robot touches walls in sharp turns, lower `lat_accel` or `brake_decel`, or raise `safety_margin`. If it is too slow, raise `lat_accel`. If it oscillates on straights, raise `smooth_window` or lower `steer_smoothing`.

---

## 6. Validation

Gazebo was not available while developing the algorithm, so the controller was validated in an **offline 2D simulator**
([`sim/offline_sim.py`](sim/offline_sim.py)). It ray-casts a LiDAR on generated closed tracks (variable width, straights, smooth and sharp turns) and drives a kinematic robot with the **same `GapFollower` class** as the ROS node. Ground-truth pose is used only to count laps and detect wall contact, never by the controller. Each run starts at a random point of the track with a random heading error of ±15°.

**Result: 8 / 8 runs completed 3 consecutive laps without touching a wall.**

| Track | Length | Tightest curve radius | Track width | Runs | Average speed | Smallest gap to a wall* |
|---|---|---|---|---|---|---|
| "Picture-like" layout (centre-line traced by hand from the challenge image: long straights, hairpin, S-bend, wide and narrow parts) | 200.6 m | 2.0 m | 2.4 m and 3.0 m (± 0.3 m variation) | 4 (2 widths × 2 start poses) | 4.77 – 4.80 m/s | 0.19 m |
| Randomly generated closed tracks (4 different layouts) | ≈ 90 m | 6.1 – 6.6 m | 2.5 m and 3.0 m (± 0.5 m variation) | 4 | 4.95 – 4.97 m/s | 0.20 m |

\* Smallest distance between the robot's body (0.5 m × 0.6 m footprint) and a wall over the whole run. The margin is small, so in Gazebo prefer a larger `safety_margin` or a lower `lat_accel` if the robot is wider or slower to respond.

Setup: 360-beam, 360° LiDAR at 40 Hz, `v_max = 5 m/s`, robot width 0.5 m, default parameters. The tightest track needed speed to drop well below 5 m/s in the curves (mean 4.8 m/s). Peak lateral acceleration reached about 10 m/s² there (slightly above the `lat_accel = 8` target because of steering filtering and speed ramping); on the gentler random tracks it stayed below 4.5 m/s².

A first version used a look-ahead tied to the range of the target. On long straights that look-ahead was too large, so corrections were too weak and the robot drifted into the wall. Making the look-ahead proportional to speed (`lookahead_gain`) fixed it; the numbers above are with this fix.

**Limitations (please read):**
* This is a kinematic model with limits on speed and steering rate. It has no tire slip, no motor dynamics and no Gazebo physics, so the constants (`lat_accel`, `brake_decel`, `safety_margin`) may need retuning in Gazebo.
* The robot is assumed to start roughly facing along the track direction (tested up to ±15°).
* A 2D LiDAR cannot see anything above or below its scan plane. The task has walls as the only obstacles.

Run it yourself:

```bash
python3 sim/offline_sim.py --laps 3 --seeds 2 --randoms 4 --beams 360
```

(requires `numpy` and `scipy`)

---

## 7. Repository layout

```
racing_gap_follower/
├── README.md
├── docs/flowchart.png, flowchart.mmd
├── config/params.yaml
├── launch/gap_follower.launch.py
├── racing_gap_follower/
│   ├── algorithm.py          # pure-Python controller (testable without ROS)
│   └── gap_follower.py       # ROS 2 node
├── sim/offline_sim.py        # offline validation
├── package.xml, setup.py, setup.cfg
```

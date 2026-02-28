# PyBullet UR5 RRT Motion Planning

A motion planning benchmark built with **PyBullet**, comparing two planners on a **UR5 robotic arm** navigating through a cluttered obstacle field:

| Planner | Description |
|---------|-------------|
| **Baseline RRT** | Standard Rapidly-Exploring Random Tree |
| **APF-RRT** | RRT augmented with Artificial Potential Fields for reactive obstacle avoidance |

---

## Results (Sample Run — 20 trials each)

| Metric | Baseline RRT | APF-RRT |
|--------|-------------|---------|
| Success Rate | 20 / 20 | 18 / 20 |
| Avg Planning Time (s) | 0.762 | 2.119 |
| Avg Path Length (rad) | 3.122 | 3.569 |
| Avg Nodes Expanded | 566.8 | 849.4 |
| Smoothed Path Length | — | 2.124 (from 3.300) |

> Path smoothing via random shortcutting reduced the APF-RRT path from **67 → 2 waypoints** while cutting length by **35%**.

---

## Project Structure

```
Pybullet_UR5_RRT/
├── main.py           # Entry point – experiment orchestration, GUI replay, video export
├── planner.py        # APFRRTPlanner: RRT + APF steering, collision, smoothing
├── ur5_robot.py      # UR5ROBOT: joint parsing, arm control, EE query
├── utils.py          # Simulation setup, sphere creation, CSV logging, plotting
├── results/          # Auto-generated timestamped folders per run
│   └── YYYY-MM-DD_HH-MM-SS/
│       ├── baseline_results.csv
│       ├── apf_results.csv
│       ├── summary.txt
│       ├── comparison.png
│       └── apf_motion.mp4
└── Model/
    ├── urdf/
    │   └── ur5_robotiq_85.urdf   # UR5 + Robotiq 85 gripper
    └── meshes/                    # Visual & collision mesh files
```

---

## Module Details

### `main.py` — Experiment Orchestration

Runs five sequential phases:

| Phase | Mode | Description |
|-------|------|-------------|
| 1 | `DIRECT` | Connect headless — fast collision checks only |
| 2 | `DIRECT` | 20× Baseline RRT trials → `baseline_results.csv` |
| 3 | `DIRECT` | 20× APF-RRT trials → `apf_results.csv` |
| 4 | `DIRECT` | Summarise both planners → `summary.txt`, `comparison.png` |
| 5 | `GUI` | Replay best APF path (smoothed) → `apf_motion.mp4` |

**Start / Goal Configurations:**

```
start_q = [0, -2.3, 2.3, 0, 1.5, 0]   # Home pose
goal_q  = [0, -0.7, 0.7, 0, 1.5, 0]   # Extended-arm pose
```

**Obstacle layout (6 static spheres, radius 0.12 m):**

```
[0.4, 0.0, 0.75]    [0.5, ±0.35, 0.75]
[0.7, 0.05, 0.75]   [0.8, ±0.35, 0.75]
```

---

### `planner.py` — APFRRTPlanner

Controls the full RRT loop and APF steering.

| Method | Description |
|--------|-------------|
| `plan(start_q, goal_q)` | Main planning loop (max 1200 iters, step 0.05 rad, 5% goal bias) |
| `sample(goal_q, goal_bias)` | Biased random sampling; restricts shoulder_lift (−2.5 → −0.3) and elbow (0.2 → 2.5) |
| `nearest(tree, q_rand)` | Nearest-neighbour by Euclidean distance in joint space |
| `steer(q_near, q_rand, goal_q, step)` | Blends RRT direction + 50% goal attraction + APF repulsion (when `use_apf=True`) |
| `attractive(q, goal_q)` | Linear attractive field: `k=1.0 × (goal − q)` |
| `repulsive(q)` | Stochastic repulsive field: `k_rep / d²` within influence radius 0.25 m |
| `collision(q)` | Checks table contact, obstacle contact, and EE height < 0.68 m |
| `smooth_path(path, iterations)` | Random-shortcut smoothing via collision-free segment checks |
| `check_segment_collision(q1, q2)` | Interpolates segment at 0.02 rad resolution and checks each config |
| `compute_path_length(path)` | Sum of L2 norms between consecutive waypoints in joint space |

**APF Repulsive Force:**

```
magnitude = k_rep × (1/d − 1/d_influence) / d²
direction  = stochastic ∈ [−1, 1]⁶   (escape local minima)
```

**Steering blend (APF-RRT):**

```
direction = (q_rand − q_near) + 0.5 × (goal − q_near) + 0.02 × repulsive(q_near)
```

---

### `ur5_robot.py` — UR5ROBOT

Lightweight wrapper for joint-space control used during planning.

| Method | Description |
|--------|-------------|
| `load_robot()` | Loads `ur5_robotiq_85.urdf`, parses joints, sets initial pose |
| `parse_joint_info()` | Filters REVOLUTE joints; extracts first 6 as arm joints with their limits |
| `move_arm(joint_angles)` | `resetJointState` for all 6 arm joints (teleport, no dynamics) |
| `get_ee_position()` | Returns world-frame position of link 7 (end-effector) |

> **Note:** `resetJointState` is used instead of motor control to allow rapid collision checks during headless planning without simulating dynamics.

---

### `utils.py` — Utilities

| Function | Description |
|----------|-------------|
| `setup_simulation()` | Loads `plane.urdf` + `table.urdf`, sets gravity −9.81 |
| `create_sphere(radius, position, color)` | Static sphere obstacle (mass=0, red by default) |
| `append_to_csv(filename, row)` | Writes header on first call, appends rows on subsequent calls |
| `summarize(results)` | Computes success rate, avg time, path length, node count |
| `generate_plot(baseline, apf, save_path)` | Side-by-side bar chart of Time / Length / Nodes |

---

## Requirements

```
python >= 3.8
pybullet
numpy
opencv-python   (cv2)
matplotlib
```

Install dependencies:

```bash
pip install pybullet numpy opencv-python matplotlib
```

---

## Running the Experiment

```bash
python main.py
```

**What happens:**
1. **Headless phase** — 40 planning trials run silently (no window). Progress is fast.
2. **Terminal output** — Reports save location once complete.
3. **GUI phase** — PyBullet GUI opens, replays the best APF-RRT path (smoothed), captures `apf_motion.mp4`, then closes.

**Output files** (in `results/YYYY-MM-DD_HH-MM-SS/`):

| File | Contents |
|------|----------|
| `baseline_results.csv` | Per-trial: success, time, length, nodes |
| `apf_results.csv` | Per-trial: success, time, length, nodes |
| `summary.txt` | Aggregated comparison + smoothing stats |
| `comparison.png` | Bar chart: Baseline vs APF-RRT |
| `apf_motion.mp4` | 1024×768 video of smoothed path replay |

---

## Algorithm Overview

```
┌──────────────────────────────────────────────────────────────────┐
│  BASELINE RRT                                                    │
│  • Sample q_rand (5% goal bias)                                  │
│  • Find nearest node in tree                                     │
│  • Steer: direction = (q_rand − q_near) + 0.5·(goal − q_near)   │
│  • If collision-free → add node, check goal proximity (< 0.2)   │
│                                                                  │
│  APF-RRT (same as above, plus:)                                  │
│  • Compute repulsive force from all colliders within 0.25 m      │
│  • Add 0.02 × repulsive  to steering direction                   │
│  • If stuck (‖dir‖ < 1e-3) → inject random unit perturbation    │
│                                                                  │
│  POST-PLANNING: Random Shortcut Smoothing                        │
│  • Pick random indices i < j in path                             │
│  • If segment [i→j] is collision-free → remove intermediate nodes│
│  • Repeat for N=200 iterations                                   │
└──────────────────────────────────────────────────────────────────┘
```

---

## Configuration Tips

| Parameter | Location | Effect |
|-----------|----------|--------|
| Obstacle radius | `main.py` → `create_sphere(r, ...)` | Larger = tighter environment |
| `max_iter` | `planner.py → plan()` | More iterations = higher success, slower |
| `step_size` | `planner.py → plan()` | Larger = coarser but faster tree growth |
| `goal_bias` | `planner.py → plan()` | Higher = more greedy, may fail in tight spaces |
| `k_rep` / `influence` | `planner.py → repulsive()` | Tune APF obstacle sensitivity |
| `smooth_path iterations` | `main.py` | More = shorter path, slower post-processing |

---

## Known Limitations

- **APF local minima** — The stochastic escape (`random [−1,1]⁶`) is not guaranteed; rare configurations may still get trapped.
- **Joint-space distance** — Nearest-neighbour search and path length use L2 in joint space, which doesn't account for non-uniform end-effector displacement per radian across different joints.
- **No re-planning** — Paths are planned once; dynamic obstacles are not supported.
- **Video requires GUI** — The `apf_motion.mp4` is only generated if at least one APF trial succeeds (`best_apf_path is not None`).

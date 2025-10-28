# EKF-JPDA-Tracker (ROS2 Humble)

A clean, production-style **multi-object tracker** using **Extended Kalman Filters** and **JPDA** (Joint Probabilistic Data Association).

- Constant-Velocity EKF per track: state **[x, y, vx, vy]**
- Measurements: 2D points (e.g., camera/LiDAR detections projected to a plane)
- **JPDA** over a cluttered measurement set with gating & probability normalization
- Track lifecycle: creation, confirmation (M/N logic), coasting, deletion
- Publishes **MarkerArray** for RViz and compact track states as **String JSON**
- Includes **synthetic measurement simulator** with clutter

> Built for ROS 2 Humble. Drop-in to your sim: publish 2D detections on `/detections2d` (geometry_msgs/PoseArray).

---

## Topics

**Subscribe**
- `/detections2d` — `geometry_msgs/PoseArray` — each pose's `position.x, position.y` is a detection in meters (z ignored).

**Publish**
- `/tracks/markers` — `visualization_msgs/MarkerArray`
- `/tracks/states` — `std_msgs/String` (JSON with track id, state, cov, score)

---

## Quickstart (Local ROS2)

```bash
colcon build --symlink-install
source install/setup.bash

# 1) run the synthetic measurement publisher
ros2 run ekf_jpda sim_pub --rate 10 --targets 5 --clutter 2

# 2) run the tracker
ros2 launch ekf_jpda tracker.launch.py
```

Open RViz and add **MarkerArray** (topic `/tracks/markers`) to visualize tracks.

---

## Configuration

`configs/tracker.yaml`:
```yaml
tracker:
  dt: 0.1               # expected time step [s] (falls back to wall time if not exact)
  process_q: 1.0        # process noise spectral density
  meas_r: 0.5           # measurement noise std (meters)
  gate_sq_mahal: 9.0    # gating threshold (3-sigma^2)
  p_birth: 0.05         # new-track birth prior
  p_survive: 0.98       # survival probability
  m_confirm: 3          # M/N confirmation: needs m hits ...
  n_window: 5           # ... within N frames
  max_miss: 10          # delete after this many consecutive misses
```

---

## Docker (optional)

```bash
docker build -t ekf-jpda-tracker -f docker/Dockerfile .
docker run --rm --net=host ekf-jpda-tracker
```

---

## Files
```
EKF-JPDA-Tracker/
├── src/ekf_jpda/
│   ├── ekf_jpda/tracker_node.py       # EKF + JPDA
│   ├── ekf_jpda/sim_pub.py            # synthetic detections with clutter
│   ├── launch/tracker.launch.py       # run tracker node
│   ├── package.xml
│   ├── setup.py
│   └── setup.cfg
├── configs/tracker.yaml
├── docker/Dockerfile
└── README.md
```

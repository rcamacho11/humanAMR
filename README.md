<div align="center">

<img src="assets/logo.svg" alt="HumanAMR logo" width="120">

# HumanAMR

**An autonomous mobile robot that searches a warehouse and finds people who aren't on the map.**<br>
TurtleBot 4 · ROS 2 Jazzy · Nav2 · 2D LiDAR · C++17

[![CI](https://github.com/rcamacho11/humanAMR/actions/workflows/ci.yml/badge.svg)](https://github.com/rcamacho11/humanAMR/actions/workflows/ci.yml)
![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-navigation-2E7D32)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)

[Overview](#overview) · [How it works](#how-it-works) · [Quick start](#quick-start) · [Parameters](#parameters) · [Testing](#testing) · [Design notes](#design-notes-and-limitations)

</div>

<!-- Add a screen recording of the run here, e.g.:
<p align="center"><img src="docs/demo.gif" alt="TurtleBot 4 patrolling the warehouse and detecting two people" width="760"></p>
-->

---

## Overview

A TurtleBot 4 is dropped into a simulated warehouse with a prebuilt map. Somewhere among the shelves are people who were **not there when the map was made**. The robot has to search the building on its own, find each person, and report where they are in map coordinates.

| | |
|---|---|
| **Robot** | TurtleBot 4 (differential drive, RPLIDAR 2D LiDAR) in Gazebo |
| **Localisation** | AMCL against the static warehouse map |
| **Navigation** | Nav2 (`NavigateToPose`): global planner, controller, recoveries |
| **Search** | Visibility-aware coverage planner: decides *where to look next* |
| **Detection** | LiDAR **map differencing** + clustering + multi-scan confirmation |
| **Output** | `/human_detections` topic, RViz markers, and a CSV log |

What this repo adds on top of Nav2 is two nodes:

- **`patrol`**: picks viewpoints that cover the whole warehouse, sends them to Nav2, and stops briefly whenever a person is found.
- **`human_detector`**: compares every scan against the static map and confirms anything person-sized that shouldn't be there.

The algorithms live in a small ROS-independent C++ library (`amr_patrol_core`) with unit tests. The nodes are thin wrappers that handle topics, TF and parameters.

## How it works

```mermaid
flowchart LR
    subgraph Sim["Gazebo + Nav2 (MRTP)"]
        LIDAR["/scan<br/>LaserScan"]
        MAP["/map<br/>OccupancyGrid"]
        AMCL["AMCL<br/>map→odom TF"]
        NAV["Nav2<br/>navigate_to_pose"]
    end

    subgraph amr_patrol
        DET["human_detector"]
        PAT["patrol"]
    end

    LIDAR --> DET
    MAP --> DET
    MAP --> PAT
    AMCL -. TF .-> DET
    AMCL -. TF .-> PAT
    DET -- "/human_detections<br/>PointStamped" --> PAT
    PAT -- "goals / cancel" --> NAV
    DET -- markers --> RVIZ["RViz"]
    PAT -- markers --> RVIZ
```

### 1. Finding people: LiDAR map differencing

A person is just "an obstacle the map doesn't know about". For every scan:

1. **Project.** Look up `map ← laser` **at the scan's timestamp** (one TF lookup per scan, not per point) and transform each return into the map frame.
2. **Compare.** Precompute an exact Euclidean distance field over the static map (Felzenszwalb–Huttenlocher, O(cells)). A return more than `map_tolerance` (0.30 m) from any mapped obstacle is *unexplained*. Returns in unknown space or off the map are ignored.
3. **Sanity check.** If more than 35 % of the scan is unexplained, the robot is almost certainly mislocalised. The scan is dropped rather than turned into a burst of false positives.
4. **Cluster.** Single-linkage Euclidean clustering (0.40 m) merges a person's two legs into one object. Clusters are kept only if they are person-sized (0.1–1.0 m across, ≥ 4 points), which rejects lone noise returns as well as pallets and carts.
5. **Confirm over time.** A tracker associates clusters across scans. A candidate is only reported after **5 consistent observations**, and anything within 1.5 m of an already-reported person is the same person.

```mermaid
flowchart LR
    A[LaserScan] --> B[Transform to map<br/>at scan time]
    B --> C{Near a mapped<br/>obstacle?}
    C -- yes --> X[explained, drop]
    C -- no --> D[Unexplained points]
    D --> E{> 35% of scan?}
    E -- yes --> Y[mislocalised, skip scan]
    E -- no --> F[Euclidean clustering]
    F --> G{Person-sized?}
    G -- no --> Z[drop]
    G -- yes --> H[Tracker: ≥5 hits,<br/>not a duplicate]
    H --> I["/human_detections"]
```

### 2. Searching the building: visibility-aware coverage

Nav2 knows *how* to get somewhere. The patrol node decides *where* to go:

1. **Viewpoint lattice.** Sample free cells every 1.5 m, keeping only those at least 0.45 m from any obstacle or unknown space (robot radius 0.22 m plus margin). Goals Nav2 can't reach are never generated.
2. **Observe as you drive.** Several times a second, every pending viewpoint within sensing range (4 m) **and with line of sight** (Bresenham ray-cast on the static map) is marked observed. Shelving correctly blocks the next aisle, so the robot doesn't "cover" an aisle it never looked down.
3. **Greedy next-best-view.** Always head to the nearest pending viewpoint. If the target gets observed on the way, the goal is preempted and the robot retargets instead of driving to a point it has already seen.
4. **Failure handling.** Goals that Nav2 rejects, aborts or doesn't finish within 90 s are marked unreachable and skipped, so one bad goal can't stall the mission.

The mission ends when every viewpoint is observed or unreachable, or when `expected_humans` people have been found.

```mermaid
stateDiagram-v2
    [*] --> WaitForMap
    WaitForMap --> WaitForNav2: lattice built
    WaitForNav2 --> SelectGoal: action server up
    SelectGoal --> Navigating: send nearest pending viewpoint
    Navigating --> SelectGoal: reached / aborted / target seen en route / timeout
    Navigating --> Paused: human detected (cancel goal)
    SelectGoal --> Paused: human detected
    Paused --> SelectGoal: pause elapsed
    SelectGoal --> Done: nothing left to observe
    Navigating --> Done: all expected humans found
    Done --> [*]
```

Every goal carries a sequence number, so result callbacks from goals that were preempted or cancelled are recognised as stale and ignored. Without this, a late "aborted" from an old goal would mark the wrong viewpoint unreachable.

### What you see in RViz

| Marker | Meaning |
|---|---|
| Grey / green / red / blue spheres | Viewpoints: pending / observed / unreachable / current target |
| Red points | Scan returns the map can't explain |
| Yellow spheres | Candidates building up evidence (more opaque = more hits) |
| Green cylinders + label | Confirmed humans |

## Quick start

### Prerequisites

- Ubuntu 24.04 with **ROS 2 Jazzy**, Nav2 and Gazebo Harmonic
- The **[MRTP](https://github.com/stefanocarpin/MRTP)** workspace, built and sourced. It provides the warehouse world, the TurtleBot 4 model, the map and the tuned Nav2 parameters.

### Build

```bash
git clone https://github.com/rcamacho11/humanAMR.git
cd humanAMR
source /opt/ros/jazzy/setup.bash
source ~/MRTP/install/setup.bash        # wherever you built MRTP
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

### Run the full demo

```bash
ros2 launch amr_patrol warehouse_demo.launch.py
```

This one launch file starts Gazebo, map server, AMCL, Nav2, both patrol nodes and RViz. There are no `sleep`-based start-up delays: each node waits for `/map`, the `map → base_link` transform and the Nav2 action server before it acts.

Detections print as they happen, and a summary prints at the end:

```text
[human_detector]: HUMAN 1 detected at map (x, y)
[patrol]: Patrol finished: all 2 expected humans found
[patrol]:   Human 1: (x, y)
[patrol]:   Human 2: (x, y)
```

They are also written to `~/detected_humans.csv`.

### Run against your own Nav2 setup

If the simulator (or a real robot) and Nav2 are already running:

```bash
ros2 launch amr_patrol patrol.launch.py use_sim_time:=false rviz:=true
```

The nodes only need `/scan`, `/map`, TF (`map → base_link → laser`) and a `navigate_to_pose` action server.

## Parameters

All parameters live in [`config/patrol.yaml`](src/amr_patrol/config/patrol.yaml) and can be overridden on the command line (`--ros-args -p tracker.min_hits:=8`).

| Node | Parameter | Default | Purpose |
|---|---|---|---|
| `human_detector` | `max_detection_range` | 6.0 m | Ignore far returns, where localisation error and beam spacing grow |
| | `detector.map_tolerance` | 0.30 m | How far from the map a return can be and still count as "on the map" |
| | `detector.cluster_tolerance` | 0.40 m | Clustering distance; merges two legs into one person |
| | `detector.min/max_cluster_width` | 0.10 / 1.00 m | Person-sized gate |
| | `detector.max_unexplained_ratio` | 0.35 | Mislocalisation guard |
| | `tracker.min_hits` | 5 | Scans needed to confirm a detection |
| | `tracker.duplicate_radius` | 1.50 m | Re-detections inside this radius are the same person |
| | `csv_path` | `~/detected_humans.csv` | Empty string disables logging |
| `patrol` | `expected_humans` | 2 | Stop after this many; `0` = cover the whole map |
| | `pause_on_detection_sec` | 3.0 s | Stop at each new person; `0` = keep moving |
| | `goal_timeout_sec` | 90 s | Give up on a viewpoint after this long |
| | `coverage.waypoint_spacing` | 1.5 m | Viewpoint lattice pitch |
| | `coverage.min_clearance` | 0.45 m | Minimum distance from obstacles for a viewpoint |
| | `coverage.sensing_radius` | 4.0 m | Range at which a viewpoint counts as observed |

## Testing

The core library is plain C++ and is tested with GoogleTest. No simulator is needed:

```bash
colcon build --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select amr_patrol && colcon test-result --verbose
```

23 tests use synthetic maps and scans to cover the following:

- **Distance field**: exact Euclidean distances, unknown-space handling
- **Line of sight**: blocked by walls, clear over gaps and through doorways
- **Map differencing**: empty room gives no detections; finds a person; merges two legs; ignores points near walls; rejects pallet-sized and single-point clusters; rejects a mislocalised scan
- **Tracker**: needs repeated hits, never double-reports, tracks several people, ignores transient noise, expires stale candidates
- **Coverage**: viewpoints respect clearance, walls block observation, coverage always terminates, unreachable goals are skipped

[CI](.github/workflows/ci.yml) builds the package and runs the tests in a `ros:jazzy` container on every push.

## Design notes and limitations

Choices made on purpose, and what I'd do next:

- **Nav2 plans, this package decides.** Global and local planning, costmaps and recoveries are Nav2's job. Writing another A\* would add risk without adding capability. The patrol node only chooses goals and reacts to their outcomes.
- **Map differencing over learned detection.** With a known map and a 2D LiDAR, "anything that isn't on the map" is a strong, cheap and explainable signal. The trade-off is that it detects *any* new obstacle of person size, such as a box. Fusing the TurtleBot 4's OAK-D camera with a person detector would separate people from boxes.
- **Estimates are biased toward the sensor.** LiDAR only sees the near surface of a person, so the cluster centroid sits roughly a radius (about 0.1–0.2 m) closer to the robot than the true centre. That is fine for reporting a location; a circle fit would remove it.
- **People are assumed to be static.** The tracker is position-gated with no motion model. Walking people would need a constant-velocity Kalman filter and proper data association (for example Hungarian matching).
- **Greedy next-best-view is not optimal.** Ordering viewpoints by a TSP over path length, or scoring by information gain like frontier exploration, would shorten the route.
- **Depends on good localisation.** The mislocalisation guard catches gross failures. A tighter check would gate on AMCL's pose covariance.

## Repository layout

```text
src/amr_patrol/
├── include/amr_patrol/        # ROS-free core library headers
│   ├── grid_map.hpp           #   occupancy grid, distance field, line of sight
│   ├── map_change_detector.hpp#   map differencing + clustering
│   ├── human_tracker.hpp      #   multi-scan confirmation and de-duplication
│   ├── coverage_planner.hpp   #   viewpoint lattice + visibility-based coverage
│   └── ros_conversions.hpp
├── src/
│   ├── human_detector.cpp     # ROS 2 node: scan + map → detections, markers, CSV
│   ├── patrol_node.cpp        # ROS 2 node: coverage state machine on Nav2
│   └── *.cpp                  # core library implementation
├── test/                      # GoogleTest unit tests
├── config/patrol.yaml         # all tunable parameters
├── launch/
│   ├── warehouse_demo.launch.py   # simulator + Nav2 + patrol + RViz
│   └── patrol.launch.py           # just the patrol nodes (+ optional RViz)
└── rviz/patrol.rviz
```

## Acknowledgements

Built as the final project for a mobile robotics course at UC Merced, using the [MRTP](https://github.com/stefanocarpin/MRTP) simulation framework and the Nav2 TurtleBot 4 warehouse world.

## License

[Apache-2.0](LICENSE)

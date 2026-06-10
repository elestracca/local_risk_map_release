# Risk-Aware Local Navigation

> **Preliminary README** 

This repository contains the software for a **risk-aware local navigation** system for a
mobile robot. The robot builds a *local risk map* that fuses collision risk, localization
uncertainty and area constraints, and uses it to plan and control safe motion.

The system is split across **two ROS stacks** that run side by side and communicate through
the `ros1_bridge`:

- **`ros1/`** — risk mapping, risk-aware planning and laser/obstacle perception (ROS 1, catkin).
- **`ros2/`** — Nav2 integration: a custom costmap *risk layer* and the MPPI controller launch,
  plus the experiment tooling (ROS 2 Humble, ament/colcon).

TODO: add paper title, authors and citation (BibTeX).

---

## Repository layout

```
local_risk_map_release/
├── ros1/
│   └── src/
│       ├── darko_risk_mapper/        # core: builds the local risk maps
│       ├── darko_risk_planner/       # anytime risk-aware replanner
│       ├── circles_segments_detection/  # laser obstacle detection & tracking (pkg name: obstacle_detector)
│       └── ira_laser_tools/          # merges front/rear laser scans into one
└── ros2/
    ├── risk_layer/                   # Nav2 costmap_2d plugin consuming the risk map
    │   └── experimental_results/     # recorded CSV/log results (see below)
    └── mppi_launch/                  # Nav2 MPPI controller launch + ROS1<->ROS2 adapters
```

---

## Architecture / data flow

```
            ROS 1                          ros1_bridge                 ROS 2 (Nav2)
  ┌───────────────────────────┐                              ┌──────────────────────────────┐
  laser scans                                                
   │                                                         
   ├─ ira_laser_tools ─────────┐                             
   │     (merged scan)         │                             
   │                           ▼                             
   ├─ circles_segments_detection (tracked obstacles)         
   │                           │                             
   ▼                           ▼                             
  darko_risk_mapper ──► /darko/local_weighted_map ──bridge──► risk_layer (local costmap)
   │  (risk_local_map,                                         │
   │   merge_mapper / risk_maps_std)                           ▼
   │                                                          MPPI controller (nav2_controller)
   ▼                                                           │
  darko_risk_planner  ◄──────── goals ◄──── plan_adapter_node ◄┘
   (risk_anytime_*)
```

- **ROS 1** produces the local risk map (`/darko/local_weighted_map`) and tracked obstacles.
- The **`ros1_bridge`** forwards the risk map (and other topics) to ROS 2.
- **`risk_layer`** writes the risk map into the Nav2 local costmap, where the **MPPI** controller
  uses it for safe local control.
- **`plan_adapter_node`** relays Nav2 goals back to the ROS 1 global planner;
  **`speed_adapter_node`** converts the ROS 1 speed-filter signal into a Nav2 `SpeedLimit`.

TODO: confirm/expand this diagram and the exact topic names.

---

## ROS 1 packages (`ros1/src`)

| Package | Role |
|---|---|
| `darko_risk_mapper` | Core. Builds the local collision/risk maps and merges them. C++ nodes: `risk_local_map`, `cmd_vel_noiser`, `merge_mapper`, `risk_maps_std`; Python helpers: `risk_area_map.py`, `area_check.py`, `bumper_converter.py`, `teleport_in_goal.py`. |
| `darko_risk_planner` | Anytime risk-aware (re)planner: `risk_anytime_new.py` (risk) and `risk_anytime_std.py` (baseline). |
| `circles_segments_detection` | Laser-based obstacle detection & tracking (circles/segments). Package name is `obstacle_detector`. Third-party. |
| `ira_laser_tools` | Merges the front and rear laser scans into a single scan (`laserscan_multi_merger`). Third-party. |

### Main launch files (`darko_risk_mapper/launch`)

- **`risk_map_complete.launch`** — full *proposed* (risk-aware) pipeline: laser merge + obstacle
  detection + risk map (`merge_mapper`) + risk planner (`risk_anytime_new.py`).
- **`std_complete.launch`** — *baseline* pipeline using `risk_maps_std` and `risk_anytime_std.py`
  (no obstacle_detector).

> **Note (release):** the risk packages no longer depend on the non-standard `darko_messages`
> (`darko_risk_map_msgs` / `darko_perception_msgs`). All published topics use **standard ROS
> messages** only.

## ROS 2 packages (`ros2`)

| Package | Role |
|---|---|
| `risk_layer` | Nav2 `costmap_2d` plugin (`risk_layer::RiskLayer`) that subscribes to an external risk map (default `/darko/local_weighted_map`) and writes it into the local costmap. Optional LiDAR marking and post-recovery suppression. |
| `mppi_launch` | Launch files for the Nav2 MPPI controller and the ROS1↔ROS2 adapter nodes (`plan_adapter_node.py`, `speed_adapter_node.py`, `bridge_launch.py`). |

---

## Build



### ROS 1 (catkin)
```bash
# copy ros1/src/* into your catkin workspace src/, then:
cd ~/catkin_ws
catkin build
source devel/setup.bash
```

### ROS 2 (colcon)
```bash
# copy ros2/* into your ROS 2 workspace src/, then:
cd ~/ros2_humble
colcon build
source install/setup.bash
```

TODO: list system prerequisites — Nav2, `nav2_costmap_2d`, `ros1_bridge`, PCL, `pcl_ros`,
`laser_geometry`, etc., with versions.

---

## Running

> TODO: complete with the exact step-by-step launch order.


---

## Experiments & results (`ros2/risk_layer`)

Tooling used to produce the paper's results:

| Script | Purpose |
|---|---|

| `goal.py` | Sends navigation goals and logs per-run metrics to a CSV. |
| `perf_monitor.py` | External CPU/RAM monitor for the pipeline; writes a per-process CSV. |
| `analyze_perf.py` | Aggregates a `perf_monitor.py` CSV into per-node summary statistics. |
| `results.py` | Builds a LaTeX results table (with significance tests) from one or more result CSVs. |

Recorded result CSVs and logs live in **`ros2/risk_layer/experimental_results/`**.


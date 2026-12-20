# PDE4430 Mobile Robotics: Autonomous Multi-Object Fetch & Delivery

## Module Information

* **Author:** Syeda Mubashshira Yusuff
* **MISIS:** M01141910
* **Course:** MSc Robotics
* **Module:** Mobile Robotics
* **Module code:** PDE4430
* **Institution:** Middlesex University Dubai
* **Software / Libraries:** ROS 2 Jazzy, Gazebo Harmonic

**World:** assessment_bay

A differential-drive robot with a V-shaped front pusher cradle and two motorised flaps that autonomously finds, captures, pushes and delivers three objects into a delivery bay, then returns to its start pad. It does this with a 360° LiDAR and an RGB camera, with no human input once a run starts.

## 1. Task
| Object | Size | Delivery order |
| :--- | :--- | :--- |
| Small sphere (red) | 0.20 m diameter | 1st |
| Cylinder (green) | 0.20 x 0.40 m | 2nd |
| Large sphere (blue) | 0.60 m diameter | 3rd |

For each object the robot must grab it, push it into the delivery bay, release it, and return to the start pad before starting on the next one. Grey pillars in the arena act as obstacles.

## 2. Robot and Simulation
*   Custom differential-drive robot (`my_bot`) with a front pusher cradle and two motorised flaps.
*   Robot footprint is 0.48 m or less, and the pusher contact height is 0.04 to 0.16 m.
*   360° 2D LiDAR mounted above the pusher.
*   Forward RGB camera tilted slightly down.
*   Simulated in Gazebo Harmonic, with `/diff_drive_controller` for driving and `/flap_controller` for the flaps.

![Robot Model in RViz](docs/images/6.png)
*Custom differential-drive robot launched in RViz (`my_bot`)*

## 3. Repository Structure
```text
pde4430-mobile-robotics/
├── my_bot_description/   # URDF/Xacro: robot, gripper/flaps, sensors
├── my_bot_control/       # ros2_control: diff drive + flap controller
├── my_bot_gazebo/        # Gazebo world and spawn launch files
├── my_bot_navigation/    # SLAM config, saved map, Nav2 params
├── docs/                 # images used in this README
└── my_bot_tasks/         # Python nodes: detector + state machine
    ├── object_bay_detector.py
    └── visual_push.py
```

## 4. System Pipeline (State Machine)
The task logic lives in `visual_push.py` and runs a 7-stage state machine, repeated once per object:

| # | State | What it does |
| :--- | :--- | :--- |
| 1 | OPEN_JAW / SEARCH | Opens the flaps and searches for the current target |
| 2 | APPROACH & GRAB | Drives to the target using visual servoing and captures it |
| 3 | CLOSE & CLEAR_SPACE | Closes the flaps and clears space around the start area |
| 4 | SCAN_AFTER_GRAB / GO_START | Scans for the delivery bay (yellow bay strip) |
| 5 | PUSH | Pushes the object toward the bay |
| 6 | ENTER & RELEASE | Enters the bay and releases the object |
| 7 | REVERSE & RETURN_START | Reverses out and returns to the start pad |

## 5. Implementation Overview

### Perception (`object_bay_detector.py`)
Publishes the target's bearing and distance, and the yellow bay-strip span, on `/perception/detections`. The detector also finds the pale-blue start pad.

![Bay Strip & Object View](docs/images/3.png)
*Bay strip and object view detected by perception*

### Control (`visual_push.py`)
Turns detections into velocity commands on `/diff_drive_controller/cmd_vel` and flap commands on `/flap_controller/commands`. A bay-strip lock is held permanently once the bay has had a good view. `bay_lock_dist` depth refinement keeps the cylinder centred as it crosses the strip.

### Navigation and recovery
LiDAR corridor selection steers around the grey pillars (`DETOUR`). Stuck detection (`STUCK`) triggers a `REVERSE` exit. The cylinder uses a dedicated pillar-bypass patch. The run uses no Nav2 and no `/model_states`.

| Small Sphere Detection | Cylinder Detection | Large Sphere Detection |
| :---: | :---: | :---: |
| ![Small Sphere Detection](docs/images/1.png) | ![Cylinder Detection](docs/images/2.png) | ![Large Sphere Detection](docs/images/4.png) |
| *Small Sphere in camera view* | *Cylinder in camera view* | *Large blue sphere in camera view* |

## 6. SLAM Mapping
The arena map was built by teleoperating the robot with `slam_toolbox` (async mode), then saved with `nav2_map_server`.

![SLAM Map](docs/images/5.png)
*Arena SLAM map (`assessment_bay_map`)*

## 7. Build and Run
```bash
# Build
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# 1. Launch Gazebo with the robot and assessment_bay world
ros2 launch my_bot_gazebo <your_gazebo_launch_file>.py

# 2. Start perception and the delivery state machine
ros2 run my_bot_tasks object_bay_detector
ros2 run my_bot_tasks visual_push
```

## 8. Results: 7-Trial Autonomous Delivery Log

### 7-Trial Autonomous Delivery Log (All 3 Objects — Random Order/Layout)

| Trial | Small Sphere | Cylinder | Large Sphere | Delivered | Returned to Start | Time | Bay Lock Span | Notes / What Happened |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **Trial 1** | Yes | Yes | Yes | **3 / 3** | **3 / 3** | `05:26` | `0.82` | Smooth baseline run; clean `PUSH` → `ENTER` → `RELEASE` on all three. |
| **Trial 2** | Yes | Yes | Yes | **3 / 3** | **2 / 3** | `06:14` | `0.78` | Grabbed all three cleanly; grazed a pillar on the final `RETURN_START` and timed out close to the pad. |
| **Trial 3** | Yes | Yes | No | **2 / 3** | **2 / 3** | `02:40` | `0.00` | `large_sphere` missed bay lock after grab and got stuck in a `GO_START` ↔ `DETOUR` loop by the bay wall. |
| **Trial 4** | Yes | Yes | Yes | **3 / 3** | **3 / 3** | `05:48` | `0.80` | One extra `DETOUR` around the pillars during `PUSH` on `cylinder`, otherwise clean. |
| **Trial 5** | Yes | Yes | Yes | **2 / 3** | **2 / 3** | `07:01` | `0.69` | Long `PUSH` stall on `large_sphere` (~2 min right at the bay mouth) before timing out. |
| **Trial 6** | Yes | Yes | Yes | **3 / 3** | **3 / 3** | `04:55` | `0.76` | Best run; `bay_lock_dist` depth refinement kept `cylinder` centered past the strip. |
| **Trial 7** | Yes | Yes | Yes | **3 / 3** | **3 / 3** | `05:19` | `0.85` | Consistent full cycle with zero `STUCK` triggers and clean `REVERSE` exits. |

* **Overall Summary (Random 3-Object Runs):** **5 / 7** trials delivered **3 / 3** objects (**19 / 21** total objects delivered); average full-success time **`05:32`**.

## 9. Demo Video
The demo video shows the system pipeline, the SLAM map, a full Trial 1 run (all three objects), and the 7-trial results table. "https://youtu.be/AwS27vmEs7U?si=D81joz28Ko8mhKmQ"

## 10. Repository Link

"https://github.com/syedamubashshiray/PDE4430-Mobile-Robotics-Coursework.git"

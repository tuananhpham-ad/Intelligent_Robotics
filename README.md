<div align="center">

# 🤖 Intelligent Robotics with TurtleBot 4

**SLAM · Nav2 navigation · QR-driven missions · Voice feedback · Odometry trajectories**

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![Python 3](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![TurtleBot 4](https://img.shields.io/badge/Robot-TurtleBot%204-0F9D58)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV-5C3EE8?logo=opencv&logoColor=white)

*ROS 2 workspace built during the Summer Program on Intelligent Robots, Guangxi Normal University, China (2026)*

</div>

---

## 📌 Overview

The robot maps an indoor area, localizes itself on the saved map, and runs an autonomous mission:
it drives to QR code stations, reads the task written on each code, goes to the matching destination,
announces each step by voice, and finishes at the end point. A separate package drives geometric
trajectories (square, figure 8, star) from odometry feedback and shows the real path live in RViz.

```mermaid
flowchart LR
    A[🗺️ SLAM mapping<br/>slam_toolbox] --> B[📍 Localization<br/>AMCL + saved map]
    B --> C[🧭 Nav2<br/>go to QR waypoint]
    C --> D[📷 Read QR<br/>OAK-D camera]
    D --> E[🔊 Play voice<br/>&lt;payload&gt;.mp3]
    E --> F[🎯 Go to matching<br/>destination]
    F -->|more QR codes| C
    F -->|all done| G[🏁 End point<br/>end.mp3]
```

## ✨ Features

| | Feature | How |
| :-: | --- | --- |
| 🗺️ | Map building and saving | `slam_toolbox`, `nav2_map_server` |
| 📍 | Localization and navigation on a saved map | AMCL + Nav2 |
| 🧭 | Single or multi waypoint navigation from CSV files | `nav_goal` |
| 📷 | QR code detection from the OAK-D camera | `qr_track_alvar` → `/qr_track_result` |
| 🔊 | Voice announcement for each QR code and arrival | `qr_code_voice_node` (Pygame) |
| 📐 | Square, figure 8 and star trajectories from odometry | `pattern_trajectory` |
| 📈 | Live robot path in RViz | `path_node` → `/robot_path` |

## 📦 Packages

| Package | Role |
| --- | --- |
| `turtlebot4_navigation` | Launch files and configs for SLAM, localization and Nav2 |
| `turtlebot4_description` | TurtleBot 4 URDF model |
| `turtlebot4_node`, `turtlebot4_msgs` | TurtleBot 4 node and messages |
| `nav_goal` | Navigation to one point (`single_point_nav`) or a list of points (`multi_point_nav`) |
| `qr_track_alvar` | QR scanner (`qr_scanner`) and the patrol mission (`patrol_mission`) |
| `qr_code_voice_node` | Plays an MP3 for each QR result or `/Voice` command |
| `cmd_vel_publisher` | Sample velocity commands on `/cmd_vel` |
| `pattern_trajectory` | Geometric trajectories driven by odometry |
| `path_node` | Converts `/odom` into `nav_msgs/Path` for RViz |

## 🛠️ Requirements

- Ubuntu 22.04 with ROS 2 Humble
- A TurtleBot 4 that is brought up, with `/odom`, `/scan` and the OAK-D camera topics publishing
- ROS 2 packages: TurtleBot 4, Nav2, `slam_toolbox`, `cv_bridge`, `teleop_twist_keyboard`
- Python 3 with OpenCV and Pygame: `sudo apt install python3-opencv python3-pygame`

> [!NOTE]
> The commands below assume the workspace lives at `~/training_code`, which matches the paths used in the scripts.
> If you use another folder, see **Data configuration** below.

## 🚀 Quick start

```bash
cd ~/training_code
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Every new terminal needs both setup files:

```bash
source /opt/ros/humble/setup.bash
source ~/training_code/install/setup.bash
```

If bringup is not running on the robot, restart the service and check the topics:

```bash
sudo systemctl restart turtlebot4.service
ros2 topic list
```

## 🧪 Usage

### 1. Build and save a map

```bash
ros2 launch turtlebot4_navigation slam.launch.py          # terminal 1
ros2 run teleop_twist_keyboard teleop_twist_keyboard      # terminal 2: drive around
ros2 run nav2_map_server map_saver_cli \
  -f ~/training_code/src/turtlebot4_navigation/maps/map   # save when done
```

> [!TIP]
> `./gmapping.sh` opens SLAM, RViz and teleop in one go; `./save_map.sh` saves to the default map path.

### 2. Localize and start Nav2

```bash
ros2 launch turtlebot4_navigation localization.launch.py \
  map:=$HOME/training_code/src/turtlebot4_navigation/maps/map.yaml   # terminal 1
ros2 launch turtlebot4_navigation nav2.launch.py                    # terminal 2
```

Set the initial pose in RViz, wait until Nav2 is active, then send goals:

```bash
ros2 run nav_goal single_point_nav
ros2 run nav_goal multi_point_nav
```

> [!TIP]
> `./go.sh` opens localization, Nav2, RViz and the QR scanner in separate tabs (fixed to `~/training_code`).

### 3. Scan QR codes

```bash
ros2 run qr_track_alvar qr_scanner
ros2 topic echo /qr_track_result
```

The default camera topic is `/oakd/rgb/preview/image_raw/compressed`. To use another one:

```bash
ros2 run qr_track_alvar qr_scanner --ros-args \
  -p camera_topic:=/your/camera/topic/compressed
```

### 4. Run the full QR + voice patrol mission

The robot must be localized and Nav2 must be active first.

```bash
ros2 launch qr_track_alvar qr_voice_patrol.launch.py \
  waypoints_file:=$HOME/training_code/coordinates.csv \
  audio_directory:=$HOME/training_code/voice
```

The robot visits each waypoint, waits for a new QR code, plays `<QR payload>.mp3`, and plays `end.mp3` when the mission is complete.

<details>
<summary>Run only QR scanning + voice (no navigation)</summary>

```bash
ros2 launch qr_code_voice_node qr_code_voice.launch.py \
  run_voice_node:=true \
  voice_dir:=$HOME/training_code/voice
```

</details>

### 5. Draw geometric trajectories

Start the robot and odometry, then:

```bash
ros2 launch pattern_trajectory experiment4.launch.py
```

In RViz set **Fixed Frame** to `odom`, add a **Path** display and select `/robot_path`.

<details>
<summary>Run a single shape at low speed while tuning</summary>

```bash
ros2 run pattern_trajectory pattern_trajectory --ros-args \
  -p patterns:="['square']" \
  -p linear_speed:=0.10
```

All control parameters are described in [`src/pattern_trajectory/README.md`](src/pattern_trajectory/README.md).

</details>

## ⚙️ Data configuration

### Waypoints

Each line of a waypoint file is `[x, y, yaw_deg]`.

| File | Used by |
| --- | --- |
| `coordinates.csv` | Waypoints for the QR + voice patrol mission |
| `points/qr_code_points.csv` | QR stations for `nav_goal/multi_point_nav.py` |
| `points/wirefram_points.csv` | Destinations matching each QR result, plus the end point |

> [!WARNING]
> - `qr_voice_patrol.launch.py` looks for `config/coordinates.csv` inside `qr_track_alvar` by default, and that file is not in the repo. Always pass `waypoints_file` as shown above.
> - `multi_point_nav.py` reads from `/home/turtlebot4/training_code/points/`. If your workspace is elsewhere, edit the two paths at the end of that file and rebuild.

### Voice files

| File | Played when |
| --- | --- |
| `voice/1.mp3`, `2.mp3`, `3.mp3` | A QR code with that payload is detected |
| `voice/1_1.mp3`, `2_2.mp3`, `3_3.mp3` | The robot reaches the matching destination |
| `voice/end.mp3` | The mission is complete |

File names must match the QR payload. Pygame needs a working audio device; if there is no sound, check the mixer and audio permissions.

## 📡 Main topics

| Topic | Type | Role |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Velocity commands |
| `/odom` | `nav_msgs/Odometry` | Odometry |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR scan |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL pose |
| `/qr_track_result` | `std_msgs/String` | Decoded QR content |
| `/Voice` | `std_msgs/Int8` | Voice playback command |
| `/robot_path` | `nav_msgs/Path` | Robot path for RViz |

## 🗂️ Repository layout

```text
.
├── src/                  # ROS 2 packages
├── points/               # Waypoints for the multi point QR task
├── voice/                # MP3 announcements
├── coordinates.csv       # Waypoints for the patrol mission
├── gmapping.sh           # SLAM + RViz + teleop
├── save_map.sh           # Save the map
└── go.sh                 # Localization + Nav2 + RViz + QR scanner
```

## 🦺 Safety and troubleshooting

- Test at low speed in a clear area and be ready to stop the robot.
- Never run two nodes that publish to `/cmd_vel` at the same time.
- Quick health checks: `ros2 topic echo /odom`, `/scan`, `/qr_track_result`.
- Package not found after a build: run `source install/setup.bash` again in that terminal.
- Unstable localization: check the map, the initial pose and the TF frames before sending goals.

## 📚 More docs

- [`src/qr_track_alvar/README.md`](src/qr_track_alvar/README.md): navigation + QR + voice mission
- [`src/pattern_trajectory/README.md`](src/pattern_trajectory/README.md): geometric trajectories and RViz display

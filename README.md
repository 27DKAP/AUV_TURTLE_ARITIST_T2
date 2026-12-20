# auv_turtle_artist

ROS 2 Humble package for TurtleSim shape drawing (`DrawShape` action), distance/completion statistics (`GetStats` service), and TF2-based follower control.

## Build and Launch Instructions

~~~~bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone [https://github.com/27DKAP/AUV_TURTLE_ARITIST_T2.git](https://github.com/27DKAP/AUV_TURTLE_ARITIST_T2.git) auv_turtle_artist
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select auv_turtle_artist --symlink-install
source ~/ros2_ws/install/setup.bash
ros2 launch auv_turtle_artist artist.launch.py linear_speed:=2.0
~~~~

## Parameter Reference Tables

### `shape_server`
| Parameter | Default | Notes |
| --- | --- | --- |
| `linear_speed` | `2.0` | Forward speed (`> 0.0`) |
| `angular_speed` | `1.5` | Turn speed (`> 0.0`) |
| `pen_r`, `pen_g`, `pen_b` | `255` | RGB pen color (`0..255`) |
| `pen_width` | `3` | Pen width (`> 0`) |

### `tf_broadcaster` & `tf_follower`
| Parameter | Default | Notes |
| --- | --- | --- |
| `tf_rate_hz` | `30.0` | TF broadcast frequency |
| `standoff_distance` | `1.5` | Target follow distance |
| `follow_kp_linear` | `1.5` | Linear proportional gain |
| `follow_kp_angular` | `4.0` | Angular proportional gain |
| `max_follow_linear_speed` | `3.0` | Linear speed clamp |
| `max_follow_angular_speed` | `4.0` | Angular speed clamp |
| `control_rate_hz` | `30.0` | Follower control loop rate |

## Screenshots
- `rqt_graph`: ![rqt_graph](docs/rqt_graph.png)
- `tf2` tree: ![tf2 tree](docs/tf2_tree.png)

## Output from `ros2 doctor`
See [docs/ros2_doctor.txt](docs/ros2_doctor.txt) (or paste the summary/report output here).

## Limitations / Edge Cases
- Open-loop timing in `shape_server` can accumulate drift across sides.
- `tf_broadcaster` cancels `_spawn_timer` when dispatching the async `/spawn` request, so failed spawns do not auto-retry.
- `stats_node` accumulates pose deltas across `/reset` or teleports.
- Mixing `rosidl_generate_interfaces` with Python package installation requires consistent sourcing/import paths.

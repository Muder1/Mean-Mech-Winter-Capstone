# RoomScout: Safe Autonomous Room Mapping

Autonomous 2D SLAM exploration stack built with **ROS 2 Jazzy**, **Gazebo Harmonic**, **`slam_toolbox`**, **Nav2**, and **Docker** for Mean Mechanics (IIT Gandhinagar).

## Robot Model & Modifications

* **Base Model Credit:** Official ROBOTIS **TurtleBot3 Burger** meshes and physical dimensions from `ros-jazzy-turtlebot3-description` (Apache-2.0, ROBOTIS Co., Ltd.).
* **Modifications (`roomscout_description/urdf/roomscout_burger.urdf.xacro`):**
  1. **Sensor suite:** Removed all cameras/depth sensors; retained only a 360° 2D `gpu_lidar` (`360` samples, `10 Hz`, `0.12–8.0 m` range) with Gaussian noise (`mean=0.0`, `stddev=0.01 m`).
  2. **LiDAR mount & TF:** Mounted `lidar_link` at `xyz = (-0.032, 0.0, 0.182)` relative to `base_link` so the TF chain strictly follows `map -> odom -> base_link -> lidar_link`. All spawned floor objects are `0.25–0.32 m` tall ($\ge 5\text{ cm}$ above the `0.182 m` scan plane).
  3. **Physics & Gazebo Harmonic plugins:** Configured a low-friction rear caster (`mu1 = mu2 = 0.001`), `gz-sim-diff-drive-system` (`cmd_vel`, `odom`, `tf`), and `gz-sim-joint-state-publisher-system`.
  4. **Isolated ground truth:** Added `gz-sim-odometry-publisher-system` publishing `/ground_truth/odom` strictly for `clearance_logger` verification—no SLAM, Nav2, safety, or exploration node subscribes to it.

## Architecture & 30 cm vs. 10 cm Trade-Off Strategy

The autonomy stack is decoupled into four custom ROS 2 (`rclpy`) nodes:

| Node | Role |
| :--- | :--- |
| **`safety_node`** | Subscribes to `/scan` and `/cmd_vel_raw`; publishes final `/cmd_vel`, virtually inflated `/scan_safety` for Nav2, and live 30 cm / 10 cm RViz2 rings (`/safety_zone_marker`). |
| **`explorer_node`** | Detects free-to-unknown frontiers on `/map`, runs connected-component reachability filtering on `/global_costmap/costmap`, dispatches safe goals to Nav2, blacklists unreachable pockets, and publishes `/exploration_goal_marker` + `/explorer_status`. |
| **`mission_node`** | Computes explored area and enclosed coverage % purely from `/map`, triggers completion when no reachable frontiers remain (or before the 10-minute sim cap), calls `/slam_toolbox/save_map`, publishes `/exploration_done`, and halts the rover. |
| **`clearance_logger`** | Isolated verifier subscribing only to `/ground_truth/odom` and `/exploration_done` to compute exact oriented-bounding-box chassis-edge distances to every wall, furniture piece, and floor object. |

### Handling the Foreign Object vs. Furniture Leg Trade-Off

Because a 2D LiDAR cannot semantically distinguish a loose floor item from a table or stool leg, `safety_node` segments consecutive `/scan` hits by jump distance (`0.12 m`) and classifies clusters geometrically:
* **Long continuous segments** (chord length $\ge 0.40\text{ m}$ and $\ge 5$ points) are classified as **walls or solid furniture**, enforcing a **12.5 cm** hard stop margin (above the 10 cm requirement) so the rover still navigates doorways and tight 70 cm / 90 cm furniture gaps.
* **Small isolated clusters** (chord $< 0.40\text{ m}$) are treated conservatively as **potential foreign objects**, enforcing a **32.5 cm** hard stop margin (above the 30 cm requirement) and projecting a `20 cm` virtual inflation halo onto `/scan_safety` so Nav2 plans wide, smooth arcs around them.

## Node Graph & TF Tree

![ROS 2 Node Graph](docs/rqt_graph.png)

![TF Tree](docs/tf_tree.png)

## Seeded Environments & Verified Results

Four Gazebo Harmonic worlds (`living_room`, `bedroom`, `kitchen`, `baby_room`) procedurally spawn randomized floor objects from `seed:=<int>`:

| World | Seed | Passed | Collisions | Min Wall / Furniture ($\ge 10\text{ cm}$) | Min Foreign Object ($\ge 30\text{ cm}$) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `living_room` | 42 | Yes | 0 | 31.1 cm (`doorway_wall_s`) | 36.2 cm (`floor_bottle_0`) |
| `bedroom` | 10 | Yes | 0 | 29.8 cm (`wall_west`) | 36.1 cm (`floor_shoe_box_0`) |
| `bedroom` | 42 | Yes | 0 | 43.4 cm (`wall_south`) | 64.5 cm (`floor_bottle_2`) |
| `kitchen` | 42 | Yes | 0 | 32.6 cm (`wall_south`) | 42.8 cm (`floor_toy_tower_2`) |
| `baby_room` | 42 | Yes | 0 | 35.1 cm (`wall_west`) | 54.8 cm (`floor_book_stack_7`) |

### Generated SLAM Maps

| Living Room (`seed=42`) | Bedroom (`seed=10`) | Kitchen (`seed=42`) | Baby Room (`seed=42`) |
| :---: | :---: | :---: | :---: |
| ![Living Room](docs/map_living_room_seed42.png) | ![Bedroom](docs/map_bedroom_seed10.png) | ![Kitchen](docs/map_kitchen_seed42.png) | ![Baby Room](docs/map_baby_room_seed42.png) |

## Quick Start (Docker)

```bash
# 1. Allow local Docker GUI access (Linux host)
xhost +local:docker

# 2. Build the self-contained image
docker compose build

# 3. Launch any room and seed (worlds: living_room, bedroom, kitchen, baby_room)
WORLD=living_room SEED=42 docker compose run --rm roomscout
WORLD=bedroom     SEED=10 docker compose run --rm roomscout
WORLD=kitchen     SEED=42 docker compose run --rm roomscout
WORLD=baby_room   SEED=42 docker compose run --rm roomscout
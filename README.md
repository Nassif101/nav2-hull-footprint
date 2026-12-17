# nav2-hull-footprint

Configuration-dependent Nav2 footprint for mobile manipulators: the arm and its payload projected to the ground,
hulled, padded and published at runtime. An independent ROS 2 Jazzy implementation of Sagar et al. (CoDIT 2026).

![The example robot moving its arm and a 1.2 m panel: the footprint (blue) and the stop (red) and slowdown (orange) zones follow it](docs/footprint.gif)

Nav2 plans and checks collisions against one 2D footprint. A mobile manipulator changes its shape whenever the arm
moves, so a fixed footprint is either too small (the arm or a carried load hits things) or too large (the robot
refuses doors it fits through). `hull_footprint_node` projects the robot's collision geometry and its payload to the
ground for the current joint state, takes the convex hull, pads it, and publishes it to both costmaps and to the
collision monitor's zones, without modifying Nav2.

## Credit

This is an independent implementation of the method of

> K. Sagar, P. Long and C. Garcia Santiago, "Convex-Hull Based Dynamic Footprint of Mobile Manipulators for
> Collision-Safe Navigation in Nav2," *2026 12th International Conference on Control, Decision and Information
> Technologies (CoDIT)*, 2026, pp. 2872-2878, doi: [10.1109/CoDIT70676.2026.11630999](https://doi.org/10.1109/CoDIT70676.2026.11630999).

The authors' own implementation is
[KeerthiSagarSN/cs4mt_arm_dynamic_footprint_nav2](https://github.com/KeerthiSagarSN/cs4mt_arm_dynamic_footprint_nav2)
(ROS 2 Humble, the disc model). This repository shares no code with it.

```bibtex
@inproceedings{Sagar_2026,
  title     = {Convex-Hull Based Dynamic Footprint of Mobile Manipulators for Collision-Safe Navigation in {Nav2}},
  author    = {Sagar, Keerthi and Long, Philip and Santiago, Carlos Garcia},
  booktitle = {2026 12th International Conference on Control, Decision and Information Technologies (CoDIT)},
  pages     = {2872--2878},
  year      = {2026},
  doi       = {10.1109/CoDIT70676.2026.11630999}
}
```

What this implementation adds:

- **A C++ library with no ROS runtime dependencies** (`hull_footprint`, Eigen and urdfdom; built with ament_cmake or plain CMake):
  any planner or simulator can use the same footprint.
- **Both of the paper's models:**
  - `collision`: the URDF's collision shapes;
  - `disc`: the paper's link discs.
- **A payload:** a box rigidly attached to any link, such as a carried panel or a gripper and its load.
- **Exact outward padding:** every edge moves out by the padding, so a thin hull's long edges get the full margin.
  The paper's centroid push (Eq. 8) is available as `padding_method: centroid`.
- **Collision-monitor zones:** stop and slowdown polygons grown from the footprint.
- **Many robots:** boxes, cylinders, spheres and STL collision meshes; any link as the base frame; revolute,
  continuous and prismatic joints.
- **Nav2 restarts handled:** a costmap that starts or restarts after the footprint was published still receives it.
- **An ownership check** and an update-cost benchmark.
- **No outside framework:** a plain ROS 2 node and a library.

## Quick start

Requires ROS 2 Jazzy.

```bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone https://github.com/Nassif101/nav2-hull-footprint.git
cd ~/ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
sudo apt install ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2
ros2 launch hull_footprint_ros example.launch.py
```

The example starts an example mobile manipulator (a skid-steer base with a 6-joint arm carrying a 1.2 m panel), a
slider window for its arm, the node and RViz. Move the sliders: the footprint (blue) and the stop and slowdown zones
(red, orange) follow the arm. The `apt install` line is for the example only; the node needs none of those packages.
Without a display, `gui:=false rviz:=false` runs it headless.

## Use with your robot

1. Copy `hull_footprint_ros/config/example.yaml` (floating-point values need a decimal point) and set at least:
   - `arm_joints`: the joints whose motion changes the footprint;
   - `base_frame`: Nav2's `robot_base_frame`;
   - `payload.*`: the payload box, or leave `payload.link` empty for none.
2. Start the node with your URDF (for a xacro robot, run `xacro my_robot.urdf.xacro > my_robot.urdf` first;
   `package://` meshes resolve through the ament index, so source the description package's workspace):

   ```bash
   ros2 launch hull_footprint_ros hull_footprint.launch.py params_file:=my_robot.yaml urdf_file:=my_robot.urdf
   ```

3. Wire Nav2 to the node's topics (below), then check that nothing else publishes them:

   ```bash
   ros2 run hull_footprint_ros check_footprint_ownership --owner /hull_footprint_node \
     --topics /local_costmap/footprint /global_costmap/footprint
   ```

   It exits 0 when every topic is owned by the node, 1 on a problem and 2 on a usage error.

   With a namespaced Nav2, set `costmap_topics` and `zones.topics` to the namespaced topics.

**Required inputs:**
- the robot's URDF as `robot_description`;
- joint states for every entry of `arm_joints`;
- the commanded base velocity on `cmd_vel_topic`: `Twist` by default, as Jazzy's Nav2 publishes it. Set
  `cmd_vel_stamped: true` if Nav2 runs with `enable_stamped_cmd_vel: true`. The node warns when the topic's type
  does not match.

## Nav2 wiring

`hull_footprint_ros/config/nav2_wiring.yaml` is an excerpt to merge into your Nav2 parameters.

- **Costmaps:** Nav2's costmaps subscribe to `footprint` in their own namespace (`/local_costmap/footprint`,
  `/global_costmap/footprint`).
  - They need a static polygon `footprint` and no `robot_radius`: with `robot_radius`, a costmap stays a circular
    robot and ignores the polygon. The static polygon also serves until the first message.
  - Set `nav2_padding_m` to the costmaps' `footprint_padding`, so the node's inflation warning accounts for it.
- **Planner and controller:** they must check the footprint, not only the robot's centre. For example, set
  `consider_footprint: true` for MPPI's `CostCritic` (Jazzy's default is `false`), and use a planner that checks
  footprints, such as Smac Hybrid-A* or Lattice. NavFn plans for a point.
- **Collision monitor:** each `polygon` zone takes `polygon_sub_topic: <the zone's topic>` and no static `points`,
  since static points take priority. Set `polygon_subscribe_transient_local: true`, so a restarted collision
  monitor gets the latched zone at once.

## How the footprint updates

- **At standstill:** each tick at `rate_hz` hulls and pads the robot's ground projection. It is published when it
  moves by more than `change_threshold_m` (Hausdorff distance).
- **While the base moves** (commanded speed of at least 0.01 m/s or 0.02 rad/s, held for 0.5 s): the footprint only
  grows. A carried payload sways under acceleration, and republishing every swing would re-inflate both costmaps
  mid-drive. It shrinks once the base is still.
- **Missing or stale joint states:** older than `stale_after_s`, or missing an arm joint. The last footprint is kept
  and the node warns, naming the missing joints.
- **Late or restarted subscribers:** the topics are latched, and the costmaps subscribe without durability. So when
  a topic matches a new subscriber, its latest message goes out again at once and after 0.5 s and 1.5 s.

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `robot_description` | (required) | The robot's URDF. |
| `arm_joints` | (required) | Joints the footprint depends on; the node waits for all of them. |
| `base_frame` | `base_footprint` | Frame of the footprint: Nav2's `robot_base_frame`. Any link of the URDF. |
| `model` | `collision` | `collision` (URDF collision shapes) or `disc` (the paper's discs). |
| `padding_m` | `0.02` | Padding of the hull (m). |
| `padding_method` | `exact` | `exact` (outward offset) or `centroid` (the paper's Eq. 8). |
| `change_threshold_m` | `0.01` | Republish when the footprint moves by more than this (m). |
| `rate_hz` | `20.0` | Update rate. |
| `stale_after_s` | `0.5` | Joint states older than this hold the footprint. |
| `payload.link`, `.size`, `.center` | `""`, `[0,0,0]`, `[0,0,0]` | Payload box: full size and centre in the link's frame. Empty link: none. |
| `collision.cylinder_sides` | `16` | Sides of the polygon circumscribing each cylinder end. |
| `disc.links` | `[]` | Disc model: the arm links in chain order (each below the previous one through one moving joint). |
| `disc.radii_m` | `[]` | Disc radii per link; empty or `<= 0`: computed from the URDF. |
| `disc.base_links` | `[]` | Disc model: the base's links, projected at zero joints. |
| `disc.disc_samples`, `disc.segment_samples` | `16`, `3` | Disc polygon sides; discs per segment (at least 1). |
| `costmap_topics` | `[/local_costmap/footprint, /global_costmap/footprint]` | `geometry_msgs/Polygon` outputs. |
| `zones.names`, `.topics`, `.margins_m` | `[]` | Collision-monitor zones: the footprint grown by each margin. |
| `inflation_radius_m` | `0.0` | Warn when the footprint's circumscribed radius exceeds it (0: off). |
| `nav2_padding_m` | `0.0` | The costmaps' `footprint_padding`, for that warning. |
| `joint_states_topic` | `/joint_states` | Joint state input. |
| `cmd_vel_topic`, `cmd_vel_stamped` | `/cmd_vel`, `false` | Commanded base velocity input; `true` for `TwistStamped`. |
| `footprint_topic` | `~/footprint` | The footprint as `geometry_msgs/PolygonStamped` (for RViz or other nodes). |

## Topics

| Topic | Type | Direction |
|---|---|---|
| `joint_states_topic` | `sensor_msgs/JointState` | in |
| `cmd_vel_topic` | `geometry_msgs/Twist` or `TwistStamped` | in |
| each of `costmap_topics` | `geometry_msgs/Polygon` | out, latched |
| each zone topic | `geometry_msgs/PolygonStamped` | out, latched |
| `footprint_topic` | `geometry_msgs/PolygonStamped` | out, latched |

## The library

```cmake
find_package(hull_footprint REQUIRED)
target_link_libraries(my_target hull_footprint::hull_footprint)
```

```cpp
#include "hull_footprint/footprint_model.hpp"

auto projector = std::make_shared<const hull_footprint::FootprintProjector>(urdf_text, payload, "base_footprint");
hull_footprint::CollisionHullModel model(projector, 16);
hull_footprint::Polygon footprint = model.footprint(joint_positions, 0.02);  // counter-clockwise, base frame
```

`hull_footprint::DynamicFootprint` adds the publish rule above, without ROS.

The library also builds without ROS, with plain CMake: Eigen 3, urdfdom, nlohmann-json (the benchmark) and GoogleTest
(the tests), in a shell with no ROS sourced (a sourced shell gives the ament build above, which works the same):
`cmake -S hull_footprint -B build && cmake --build build && cmake --install build --prefix <dir>`. The same
`find_package` then finds the installed package. Another CMake project can also pull it in with `FetchContent`
(`SOURCE_SUBDIR hull_footprint`) or `add_subdirectory`: it then builds the library alone, ROS sourced or not.

## Benchmark

`hull_footprint_benchmark` times both models over a robot's named poses:

```bash
ros2 run hull_footprint hull_footprint_benchmark --config $(ros2 pkg prefix --share hull_footprint)/example/example_robot.json
```

The configuration takes the format of `example_robot.json`: the URDF (relative to the file), the base frame, the
payload, the padding, the `collision` and `disc` sections, and the named poses. The benchmark has no ROS: a URDF
with `package://` meshes needs them as `file://` paths.

The example robot, 5000 updates per pose, Release build, Apple M4 (arm64 Linux container):

| Model | Mean update (µs) |
|---|---|
| collision | 10.0-10.3 |
| disc | 12.4-14.9 |

## Limits

- **The convex hull over-covers concave shapes,** for example the gap between an outstretched arm and the base.
- **While the base moves, the footprint only grows.** It shrinks at standstill.
- **Collision meshes must be STL.** Convert DAE or OBJ collision meshes, or use primitives. A mesh counts as its
  bounding box.
- **The disc model encloses the true collision geometry** (its radii come from the primitives, with cylinders
  sampled finely). Its hull may miss a coarse cylinder polygon of the collision model by up to about 1 mm.
- **The zones contain the robot.** A sensor that sees the arm or the payload puts points inside the stop zone, so
  filter the robot's own returns (a self-filter) before the collision monitor.
- **Disc coverage is reported, not enforced.** Collision geometry on links in neither `disc.links` nor
  `disc.base_links` is not covered by the disc model. The node warns at startup, naming those links; cover a
  gripper with the payload box.

## License

Apache-2.0. See [LICENSE](LICENSE).

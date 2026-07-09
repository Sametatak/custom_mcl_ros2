# Custom EMCL2 Localization

This repository contains a modified ROS 2 EMCL2 localization setup for a
TurtleBot3-style 2D lidar robot in a known map. The goal is to make global
localization more reliable in kidnap-like situations, where a particle filter can
lock onto a wrong but locally plausible pose.

The baseline is `emcl2_ros2`, but this version adds a small supervision layer
around it and a few changes inside the filter behavior. The main idea is simple:
do not trust a localization result only because the particle filter has
converged. Also check whether the live scan actually fits the map.

## What Changed

The original EMCL2 particle filter is still the core localization algorithm. On
top of that, this repo adds:

- a scan-map quality node that computes an ICP-like overlap score,
- a supervisor node that decides whether the robot is localized or should keep
  searching,
- reset penalty poses for failed localization attempts,
- marker visualization for penalty poses in RViz,
- a TF lock mode that keeps the best accepted transform stable,
- a pause mode that stops unnecessary particle updates after localization is
  accepted.

This is not a full replacement for EMCL2's math. It is more like a guard layer
that prevents the filter from confidently staying in a bad local minimum.

## ICP-Like Score

EMCL2 does not publish a native ICP score. For that reason, this repo includes a
separate scan-map quality node:

```text
my_tb3_pkg/scripts/icp_scan_match_quality_node.py
```

It transforms the current lidar scan into the map frame and checks how well scan
points overlap with occupied map cells. The score is published on:

```text
/localization/als/icp_score
/localization/als/icp_metrics
```

The score is not a classical point-to-point ICP fitness value. It is a practical
2D overlap metric designed for occupancy-grid maps. In this project it is used
as a sanity check: if the particles converge but the scan-map overlap is still
bad, the pose is treated as suspicious.

## Supervisor Logic

The supervisor node is here:

```text
my_tb3_pkg/scripts/emcl2_icp_supervisor_node.py
```

It watches the ICP-like score and EMCL2 state, then publishes localization state
topics such as:

```text
/localization/emcl2/status
/localization/emcl2/is_localized
```

The rough behavior is:

1. EMCL2 searches globally after startup or reset.
2. If the filter converges and the scan-map score is good enough, localization
   is accepted.
3. Once accepted, the best `map -> odom` transform is kept stable.
4. If the score drops later, the supervisor can trigger localization again.
5. If a reset keeps returning to the same wrong area, that area gets penalized.

This avoids the common failure mode where the particle cloud collapses around a
wrong pose and then keeps refining that same wrong answer forever.

## Penalty Pose Method

When localization fails after a reset, the current candidate pose is saved as a
penalty pose. The penalty is not only position based; it also includes yaw. So a
failed hypothesis is represented roughly as:

```text
x, y, yaw, penalty_factor
```

During later global localization attempts, particles near that failed
position/orientation are down-weighted. If the same wrong place is tried again,
it becomes less attractive to the filter.

Penalty poses are cleared after a valid localization is accepted. That keeps the
system from slowly turning the whole map into a penalty area.

RViz visualization is published on:

```text
/reset_penalty_zones
```

The marker shows where the filter has already tried and failed. This makes it
easier to debug kidnap tests visually.

## TF Lock and Pause Mode

After the supervisor accepts a localization result, EMCL2 can lock the best
accepted `map -> odom` transform. This prevents the robot from jumping to an
older or worse transform right after it says `LOCALIZED`.

In the optimized config, the particle filter also pauses after localization is
accepted:

```yaml
pause_filter_when_localized: true
```

While paused, the node keeps publishing the locked TF, but it stops doing
continuous particle-cloud updates. This reduces CPU load during normal
navigation. If localization quality becomes bad again, the supervisor can put
the system back into search mode.

## Launch Files

There are only two launch files in this repo:

```text
my_tb3_pkg/launch/custom_emcl2.launch.py
my_tb3_pkg/launch/custom_emcl2_optimized.launch.py
```

Normal run:

```bash
ros2 launch my_tb3_pkg custom_emcl2.launch.py
```

Lower CPU run:

```bash
ros2 launch my_tb3_pkg custom_emcl2_optimized.launch.py
```

The optimized launch starts with Gazebo GUI and RViz disabled. To open them:

```bash
ros2 launch my_tb3_pkg custom_emcl2_optimized.launch.py gazebo_gui:=true rviz_on_start:=true
```

To test localization without the full Nav2 stack:

```bash
ros2 launch my_tb3_pkg custom_emcl2_optimized.launch.py nav2_on_start:=false
```

## Build

Clone this repository into a ROS 2 Humble workspace and build it:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone <repo-url> custom_mcl_ros2
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --parallel-workers 1 --executor sequential
source install/setup.bash
```

The single-worker build is intentional. It is slower, but it avoids unnecessary
load spikes on laptops.

## Useful Topics

```bash
ros2 topic echo /localization/emcl2/status
ros2 topic echo /localization/emcl2/is_localized
ros2 topic echo /localization/als/icp_score
ros2 topic echo /localization/als/icp_metrics
ros2 topic echo /reset_penalty_zones
```

Manual global reset:

```bash
ros2 service call /global_localization std_srvs/srv/Empty {}
```

## Notes

The map used by the launch files is:

```text
my_tb3_pkg/maps/tb3_house_cartographer.yaml
```

The Gazebo robot model is:

```text
my_tb3_pkg/models/turtlebot3_waffle_custom/model.sdf
```

This repo is mainly an experimental localization stack. The important part is
not that the ICP-like score is perfect by itself, but that EMCL2 is no longer
allowed to call a pose correct unless the scan also agrees with the map.

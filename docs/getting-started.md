# Getting started

Simulation, mapping, navigation and following. Open every terminal in the repository with the dev shell loaded (`direnv allow`).

## Preparation

```bash
just build    # build once first
just router   # terminal 1; leave it running, or nodes cannot find each other
```

Recipes such as `just sim` and `just slam` build before they launch. Start them one at a time, so that two builds do not run at once.

## Simulation

```bash
just sim                        # terminal 2: Gazebo; add headless:=true for no window
just view use_sim_time:=true    # terminal 3: RViz
just teleop                     # terminal 4: keyboard
```

In the teleop terminal `i` drives forward, `,` backward, `j` and `l` turn, Shift with `J` or `L` strafes, and `k` stops.

## Mapping

Keep the simulation and RViz running, then pick one of the two ways.

By hand, driving through both rooms with `just teleop`:

```bash
just slam use_sim_time:=true
```

Or by autonomous exploration. It brings its own SLAM and Nav2, so do not run `just slam` beside it:

```bash
just explore use_sim_time:=true
ros2 service call /exploration/enable std_srvs/srv/SetBool "{data: true}"
```

It has finished when the log says `exploration finished`. Either way, save the map:

```bash
just save-map home    # writes src/r550_navigation/maps/home.{yaml,pgm}
```

## Navigation

Stop `slam` or `explore` with Ctrl+C, and restart `just sim` so that the robot is back where mapping began.

```bash
just nav $PWD/src/r550_navigation/maps/home.yaml use_sim_time:=true
```

A ready-made map of the simulated flat is `$PWD/src/r550_simulation/maps/apartment.yaml`.

Restart RViz with the map as its fixed frame, because AMCL ignores an initial pose given in any other frame:

```bash
just view use_sim_time:=true fixed_frame:=map
```

In RViz:

1. Set the robot's position and heading with **2D Pose Estimate**.
2. Click a destination with **Nav2 Goal**.

## Following

Stop navigation. For each kind of target, restart the simulation where the target is in front of the robot.

| Target | Simulation | Detector |
|---|---|---|
| Laser (green pillar) | `just sim x:=-1.5 y:=0.3 yaw:=1.5708` | `just follow laser use_sim_time:=true` |
| ArUco marker | `just sim x:=-1.5 yaw:=3.1416` | `just follow aruco use_sim_time:=true` |
| Red line | `just sim x:=-2.3 y:=-2.0` | `just follow line use_sim_time:=true` |

Starting a detector does not move the robot. Then:

```bash
# Laser or ArUco (replace `laser` with `aruco`); Ctrl+C cancels
ros2 action send_goal /follow_object nav2_msgs/action/FollowObject "{pose_topic: follow/laser/pose}"

# Line; `data: false` stops
ros2 service call /line_follower/enable std_srvs/srv/SetBool "{data: true}"
```

## On the robot

> **Lift the wheels off the ground first.** Commands from `just teleop` bypass the collision monitor.

- On the Raspberry Pi run `just router` and `just robot` instead of `just sim`.
- Leave out `use_sim_time:=true`.
- To use RViz on a PC, no router is needed there:

  ```bash
  export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/<robot>:7447"]'
  ros2 daemon stop
  just view          # add fixed_frame:=map for navigation
  ```

The stack has not run on the real robot yet. On the first run, check `/diagnostics`, then check that an object in front of the robot appears at +x in RViz and one on its left at +y.

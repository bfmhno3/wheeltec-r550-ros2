set shell := ["bash", "-euo", "pipefail", "-c"]

model := "src/r550_description"

# List recipes
default:
    @just --list

# Install the git hooks defined in cog.toml
setup:
    cog install-hook --all --overwrite

# Format all files
fmt:
    treefmt

# Fail if any file is not formatted
fmt-check:
    treefmt --ci

# Check spelling
typos:
    typos

# Build all packages
build:
    colcon build --base-paths src --symlink-install

# Lint Python and C++
lint: build
    #!/usr/bin/env bash
    set -euo pipefail
    ruff check
    shopt -s nullglob
    for database in build/*/compile_commands.json; do
        run-clang-tidy -quiet -p "$(dirname "$database")" "^$PWD/src/"
    done

# Run all tests except the Gazebo ones
test: build
    colcon test --base-paths src --event-handlers console_cohesion+ --return-code-on-test-failure --ctest-args -LE gazebo

# Run the Gazebo tests; needs a GPU or software EGL
sim-test: build
    colcon test --base-paths src --packages-select r550_simulation --event-handlers console_cohesion+ --return-code-on-test-failure --ctest-args -L gazebo

# Run every check that needs no robot
check: fmt-check typos model-check lint test

# Copy the robot model from the r550-rs revision pinned in flake.lock
sync-model:
    rm -rf {{ model }}/meshes {{ model }}/urdf
    just render-model {{ model }}

# Fail if the robot model differs from the pinned r550-rs revision
model-check:
    #!/usr/bin/env bash
    set -euo pipefail
    dir="$(mktemp -d)"
    trap 'rm -rf "$dir"' EXIT
    just render-model "$dir"
    diff -r "$dir/urdf" {{ model }}/urdf
    diff -r "$dir/meshes" {{ model }}/meshes

[private]
render-model dest:
    mkdir -p {{ dest }}/urdf
    cp -r --no-preserve=mode "$R550_RS/urdf/meshes" {{ dest }}/meshes
    sed 's|filename="meshes/|filename="package://r550_description/meshes/|' "$R550_RS/urdf/r550.urdf" > {{ dest }}/urdf/r550.urdf

# Start the robot; lift the wheels off the ground first
robot *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_bringup robot.launch.py {{ args }}

# Simulate the robot in Gazebo
sim *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_simulation simulation.launch.py {{ args }}

# Map while driving; needs `just robot` or `just sim`
slam *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_navigation slam.launch.py {{ args }}

# Navigate in a saved map; needs `just robot` or `just sim`
nav map *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_navigation navigation.launch.py map:={{ map }} {{ args }}

# Save the map being built as src/r550_navigation/maps/<name>
save-map name: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    mkdir -p src/r550_navigation/maps
    ros2 run nav2_map_server map_saver_cli -f src/r550_navigation/maps/{{ name }}

# Explore and map; start with `ros2 service call /exploration/enable std_srvs/srv/SetBool "{data: true}"`
explore *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_exploration exploration.launch.py {{ args }}

# Detect a target to follow; start with `ros2 action send_goal /follow_object nav2_msgs/action/FollowObject "{pose_topic: follow/<target>/pose}"`; a line with `/line_follower/enable`
follow target *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_following following.launch.py target:={{ target }} {{ args }}

# Control the robot in text; needs R550_LLM_API_KEY. Ask with `ros2 topic pub -1 /assistant/request std_msgs/msg/String "{data: ...}"`
assistant *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_assistant assistant.launch.py {{ args }}

# Show a running robot in RViz
view *args: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_bringup view.launch.py {{ args }}

# Drive with the keyboard; Shift strafes
teleop:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p frame_id:=base_footprint -p speed:=0.3 -p turn:=1.0 -r cmd_vel:=cmd_vel/teleop

# Show the robot model in RViz; needs `just router` in another terminal
display: build
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 launch r550_description display.launch.py
# Run the Zenoh router, which nodes need to find each other
router:
    ros2 run rmw_zenoh_cpp rmw_zenohd

# Remove build output
clean:
    rm -rf build install log

# Create a release commit, tag and changelog entry
release:
    cog bump --auto

# Set the version of every package; called by `cog bump`
[private]
set-version version:
    sed -i 's|<version>.*</version>|<version>{{ version }}</version>|' src/*/package.xml

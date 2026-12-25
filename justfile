set shell := ["bash", "-euo", "pipefail", "-c"]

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

# Run all tests
test: build
    colcon test --base-paths src --event-handlers console_cohesion+ --return-code-on-test-failure

# Run every check that needs no robot
check: fmt-check typos lint test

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

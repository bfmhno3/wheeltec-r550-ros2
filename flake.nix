{
  description = "ROS 2 host software for the WHEELTEC R550 omni robot";

  inputs = {
    nix-ros-overlay.url = "github:lopsided98/nix-ros-overlay/master";
    # The binary cache only holds packages built with the overlay's own nixpkgs.
    nixpkgs.follows = "nix-ros-overlay/nixpkgs";
    # Firmware repository: source of the robot model and the serial protocol.
    r550-rs = {
      url = "github:bfmhno3/wheeltec-r550-rs";
      flake = false;
    };
  };

  nixConfig = {
    extra-substituters = [
      "https://attic.iid.ciirc.cvut.cz/ros"
      "https://ros.cachix.org"
    ];
    extra-trusted-public-keys = [
      "ros:JR95vUYsShSqfA1VTYoFt1Nz6uXasm5QrcOsGry9f6Q="
      "ros.cachix.org-1:dSyZxI8geDCJrwgvCOHDoAfOm5sV1wCPjBkKL+38Rvo="
    ];
  };

  outputs =
    {
      nixpkgs,
      nix-ros-overlay,
      r550-rs,
      ...
    }:
    let
      systems = [
        "x86_64-linux"
        "aarch64-linux"
      ];
      forEachSystem =
        f:
        nixpkgs.lib.genAttrs systems (
          system:
          f (
            import nixpkgs {
              inherit system;
              overlays = [ nix-ros-overlay.overlays.default ];
            }
          )
        );
    in
    {
      devShells = forEachSystem (pkgs: {
        default = pkgs.mkShell {
          packages = [
            pkgs.clang-tools
            pkgs.cocogitto
            pkgs.colcon
            pkgs.gersemi
            pkgs.just
            pkgs.nixfmt
            pkgs.ruff
            pkgs.taplo
            pkgs.treefmt
            pkgs.typos
            pkgs.yamlfmt
            pkgs.curl
            pkgs.nlohmann_json
            (pkgs.rosPackages.lyrical.buildEnv {
              # Packages built in this workspace take precedence over the ones from Nix.
              underlay = true;
              paths =
                with pkgs.rosPackages.lyrical;
                [
                  # Listed directly because buildEnv otherwise gets only the `dev` output that
                  # dependents propagate, which lacks the CMake files.
                  ament-cmake-core
                  ament-cmake-gtest
                  ament-cmake-ros
                  aruco-ros
                  camera-calibration
                  cv-bridge
                  diagnostic-updater
                  image-transport
                  image-transport-plugins
                  joint-state-publisher
                  joy
                  launch-pytest
                  nav2-amcl
                  nav2-behaviors
                  nav2-bt-navigator
                  nav2-collision-monitor
                  nav2-controller
                  nav2-lifecycle-manager
                  nav2-map-server
                  nav2-mppi-controller
                  nav2-msgs
                  nav2-navfn-planner
                  nav2-planner
                  nav2-rviz-plugins
                  nav2-smoother
                  nav2-velocity-smoother
                  nav2-waypoint-follower
                  opennav-following
                  rmw-zenoh-cpp
                  robot-localization
                  robot-state-publisher
                  ros-base
                  rviz2
                  slam-toolbox
                  teleop-twist-joy
                  teleop-twist-keyboard
                  tf2-geometry-msgs
                  twist-mux
                  usb-cam
                  web-video-server
                  yaml-cpp-vendor
                ]
                # Gazebo is only used on the development PC, not on the Pi.
                ++ pkgs.lib.optionals pkgs.stdenv.hostPlatform.isx86_64 [
                  ros-gz-bridge
                  ros-gz-image
                  ros-gz-sim
                ];
            })
          ];
          env = {
            CMAKE_BUILD_TYPE = "RelWithDebInfo";
            CMAKE_EXPORT_COMPILE_COMMANDS = "ON";
            # RViz renders through GLX, which Qt's Wayland backend does not provide.
            QT_QPA_PLATFORM = "xcb";
            # With Qt's high-DPI scaling the RViz 3D view flickers under XWayland. The simulation launch
            # file turns it on again for Gazebo.
            QT_ENABLE_HIGHDPI_SCALING = "0";
            R550_RS = "${r550-rs}";
            # Lets headless Gazebo render with the same Mesa as RViz.
            __EGL_VENDOR_LIBRARY_DIRS = "${pkgs.mesa}/share/glvnd/egl_vendor.d";
            RMW_IMPLEMENTATION = "rmw_zenoh_cpp";
            # Gazebo runs on one machine. Its default multicast discovery finds nothing on hosts
            # whose multicast route goes to an interface that does not loop back.
            GZ_IP = "127.0.0.1";
          };
          shellHook = ''
            # The host's GL driver can need a newer glibc than this shell has, so RViz must load the
            # Mesa built against the same nixpkgs.
            export LD_LIBRARY_PATH="${pkgs.mesa}/lib''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

          ''
          # The Gazebo window needs QML modules that its package does not bring along.
          + pkgs.lib.optionalString pkgs.stdenv.hostPlatform.isx86_64 ''
            export QML_IMPORT_PATH="${pkgs.qt6.qtdeclarative}/lib/qt-6/qml:${pkgs.qt6.qt5compat}/lib/qt-6/qml''${QML_IMPORT_PATH:+:$QML_IMPORT_PATH}"
          ''
          + ''
            # Completion needs an interactive shell; direnv only exports variables.
            if [[ $- == *i* && -z ''${DIRENV_IN_ENVRC-} ]]; then
              eval "$(${pkgs.python3Packages.argcomplete}/bin/register-python-argcomplete ros2)"
              eval "$(${pkgs.python3Packages.argcomplete}/bin/register-python-argcomplete colcon)"
            fi
          '';
        };
      });
    };
}

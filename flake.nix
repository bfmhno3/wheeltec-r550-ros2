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
            (pkgs.rosPackages.lyrical.buildEnv {
              # Packages built in this workspace take precedence over the ones from Nix.
              underlay = true;
              paths = with pkgs.rosPackages.lyrical; [
                # Listed directly because buildEnv otherwise gets only the `dev` output that
                # dependents propagate, which lacks the CMake files.
                ament-cmake-core
                ament-cmake-ros
                joint-state-publisher
                launch-pytest
                rmw-zenoh-cpp
                robot-state-publisher
                ros-base
                rviz2
              ];
            })
          ];
          env = {
            CMAKE_BUILD_TYPE = "RelWithDebInfo";
            CMAKE_EXPORT_COMPILE_COMMANDS = "ON";
            # RViz renders through GLX, which Qt's Wayland backend does not provide.
            QT_QPA_PLATFORM = "xcb";
            # With Qt's high-DPI scaling the RViz 3D view flickers under XWayland.
            QT_ENABLE_HIGHDPI_SCALING = "0";
            R550_RS = "${r550-rs}";
            RMW_IMPLEMENTATION = "rmw_zenoh_cpp";
          };
          shellHook = ''
            # The host's GL driver can need a newer glibc than this shell has, so RViz must load the
            # Mesa built against the same nixpkgs.
            export LD_LIBRARY_PATH="${pkgs.mesa}/lib''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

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

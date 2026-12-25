"""Simulate the robot in Gazebo, with the real driver and state estimation behind an emulator."""

import math
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The generated URDF has neither inertia nor collision geometry, so the body is approximated.
MASS_KG = 3.0
RADIUS_M = 0.135
HEIGHT_M = 0.19
# The lidar skips visuals with this flag, so that it does not see the robot itself.
ROBOT_VISIBILITY = 2
LIDAR_SAMPLES = 450


def link_poses(urdf):
    """Pose of every link in base_footprint, with all joints at zero."""
    joints = {}
    for joint in urdf.findall("joint"):
        origin = joint.find("origin")
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
        joints[joint.find("child").get("link")] = (joint.find("parent").get("link"), xyz, rpy)

    poses = {"base_footprint": ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])}

    def resolve(link):
        if link not in poses:
            parent, xyz, rpy = joints[link]
            parent_xyz, parent_rpy = resolve(parent)
            # Adding poses only holds below unrotated parents, which this model has.
            assert parent_rpy == [0.0, 0.0, 0.0], parent
            poses[link] = ([a + b for a, b in zip(parent_xyz, xyz, strict=True)], rpy)
        return poses[link]

    for link in joints:
        resolve(link)
    return poses


def robot_sdf(urdf_text: str) -> str:
    """One rigid body with the URDF's meshes, its sensors and a holonomic drive."""
    urdf = ET.fromstring(urdf_text)
    poses = link_poses(urdf)

    def pose(link):
        xyz, rpy = poses[link]
        return "<pose>" + " ".join(str(v) for v in [*xyz, *rpy]) + "</pose>"

    visuals = []
    for link in urdf.findall("link"):
        mesh = link.find("visual/geometry/mesh")
        if mesh is None:
            continue
        package, path = mesh.get("filename").removeprefix("package://").split("/", 1)
        uri = (get_package_share_path(package) / path).as_uri()
        visuals.append(f"""
        <visual name="{link.get("name")}">
          {pose(link.get("name"))}
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
          <visibility_flags>{ROBOT_VISIBILITY}</visibility_flags>
        </visual>""")

    lidar_increment = 2 * math.pi / LIDAR_SAMPLES
    ixx = MASS_KG * (3 * RADIUS_M**2 + HEIGHT_M**2) / 12
    izz = MASS_KG * RADIUS_M**2 / 2
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="r550">
    <link name="base_footprint">
      <inertial>
        <pose>0 0 0.06 0 0 0</pose>
        <mass>{MASS_KG}</mass>
        <inertia><ixx>{ixx}</ixx><iyy>{ixx}</iyy><izz>{izz}</izz></inertia>
      </inertial>
      <collision name="body">
        <pose>0 0 {HEIGHT_M / 2} 0 0 0</pose>
        <geometry>
          <cylinder><radius>{RADIUS_M}</radius><length>{HEIGHT_M}</length></cylinder>
        </geometry>
        <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface>
      </collision>{"".join(visuals)}
      <sensor name="lidar" type="gpu_lidar">
        {pose("lidar_link")}
        <topic>scan</topic>
        <gz_frame_id>lidar_link</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>true</always_on>
        <lidar>
          <scan>
            <horizontal>
              <samples>{LIDAR_SAMPLES}</samples>
              <min_angle>{-math.pi}</min_angle>
              <max_angle>{math.pi - lidar_increment}</max_angle>
            </horizontal>
          </scan>
          <range><min>0.10</min><max>12.0</max></range>
          <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
          <visibility_mask>{0xFFFFFFFF & ~ROBOT_VISIBILITY}</visibility_mask>
        </lidar>
      </sensor>
      <sensor name="imu" type="imu">
        {pose("controller_link")}
        <topic>sim/imu</topic>
        <gz_frame_id>controller_link</gz_frame_id>
        <update_rate>100</update_rate>
        <always_on>true</always_on>
      </sensor>
      <sensor name="camera" type="camera">
        {pose("camera_link")}
        <topic>camera/image_raw</topic>
        <gz_frame_id>camera_optical_frame</gz_frame_id>
        <update_rate>15</update_rate>
        <always_on>true</always_on>
        <camera>
          <camera_info_topic>camera/camera_info</camera_info_topic>
          <horizontal_fov>1.1257</horizontal_fov>
          <image><width>640</width><height>480</height></image>
          <clip><near>0.05</near><far>20</far></clip>
        </camera>
      </sensor>
    </link>
    <!-- The rollers are not simulated: the body moves at the velocity the emulator asks for. -->
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <topic>sim/cmd_vel</topic>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
      <dimensions>2</dimensions>
      <odom_publish_frequency>50</odom_publish_frequency>
      <odom_topic>sim/odom</odom_topic>
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_footprint</robot_base_frame>
    </plugin>
  </model>
</sdf>
"""


def simulation(context):
    share = get_package_share_path("r550_simulation")
    world = share / "worlds" / "apartment.sdf"
    urdf = get_package_share_path("r550_description") / "urdf" / "r550.urdf"
    gz_sim = get_package_share_path("ros_gz_sim") / "launch" / "gz_sim.launch.py"
    robot = get_package_share_path("r550_bringup") / "launch" / "robot.launch.py"

    gz_args = f"-r {world}"
    if LaunchConfiguration("headless").perform(context).lower() == "true":
        gz_args += " -s --headless-rendering"
    port = LaunchConfiguration("port")
    use_sim_time = {"use_sim_time": True}
    return [
        # The dev shell turns Qt's high-DPI scaling off for RViz; the Gazebo window needs it.
        SetEnvironmentVariable("QT_ENABLE_HIGHDPI_SCALING", "1"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_sim)),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            parameters=[
                {
                    "world": "r550",
                    "name": "r550",
                    "string": robot_sdf(urdf.read_text()),
                    "x": float(LaunchConfiguration("x").perform(context)),
                    "y": float(LaunchConfiguration("y").perform(context)),
                    "Y": float(LaunchConfiguration("yaw").perform(context)),
                }
            ],
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": str(share / "config" / "bridge.yaml")}, use_sim_time],
        ),
        Node(
            package="ros_gz_image",
            executable="image_bridge",
            arguments=["camera/image_raw"],
            parameters=[use_sim_time],
        ),
        Node(
            package="r550_simulation",
            executable="emulator_node",
            name="controller_emulator",
            parameters=[{"plant": "gazebo", "port_link": port}, use_sim_time],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(robot)),
            launch_arguments={
                "use_sim_time": "true",
                "lidar": "false",
                "camera": "false",
                "base_port": port,
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            DeclareLaunchArgument(
                "port",
                default_value="/tmp/r550_controller",
                description="Symlink to the emulated controller port",
            ),
            OpaqueFunction(function=simulation),
        ]
    )

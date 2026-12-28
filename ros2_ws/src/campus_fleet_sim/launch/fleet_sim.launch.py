import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


CAMPUS_ROOT = "/home/utkarsh/ait_ws/AIT_Gazebo_SDF"

ROBOTS = [
    {
        "ns": "bot_1",
        "x": -18.0,
        "y": -95.0,
        "z": 0.06,
        "yaw": -1.5708,
        "rgb": ("0.10", "0.52", "1.00"),
    },
    {
        "ns": "bot_2",
        "x": 18.0,
        "y": -95.0,
        "z": 0.06,
        "yaw": -1.5708,
        "rgb": ("0.15", "0.78", "0.35"),
    },
    {
        "ns": "bot_3",
        "x": -42.0,
        "y": -55.0,
        "z": 0.06,
        "yaw": 1.5708,
        "rgb": ("1.00", "0.58", "0.08"),
    },
]


def _render_nav2_params(template_path: str, ns: str) -> str:
    with open(template_path, "r") as f:
        text = f.read().replace("__NS__", ns)
    data = yaml.safe_load(text)
    wrapped = {ns: data}
    out_path = os.path.join(tempfile.gettempdir(), f"nav2_params_{ns}.yaml")
    with open(out_path, "w") as f:
        yaml.safe_dump(wrapped, f, sort_keys=False)
    return out_path


def generate_launch_description():
    pkg_share = get_package_share_directory("campus_fleet_sim")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world_file = os.path.join(CAMPUS_ROOT, "world_fleet.sdf")
    map_yaml = os.path.join(CAMPUS_ROOT, "maps", "campus_clean.yaml")
    models_dir = os.path.join(CAMPUS_ROOT, "models")
    xacro_file = os.path.join(pkg_share, "urdf", "ev_bot.urdf.xacro")
    nav2_template = os.path.join(pkg_share, "config", "nav2_params_template.yaml")

    existing_res = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    os.environ["GZ_SIM_RESOURCE_PATH"] = (
        f"{models_dir}:{existing_res}" if existing_res else models_dir
    )

    headless = LaunchConfiguration("headless")

    declare_headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo headless (-s --headless-rendering)",
    )

    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_file}", "on_exit_shutdown": "true"}.items(),
        condition=UnlessCondition(headless),
    )

    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": f"-r -s --headless-rendering {world_file}",
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(headless),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{"use_sim_time": True, "yaml_filename": map_yaml}],
    )

    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[
            {"use_sim_time": True, "autostart": True, "node_names": ["map_server"]}
        ],
    )

    actions = [declare_headless, gz_gui, gz_headless, clock_bridge, map_server, map_lifecycle]

    for rb in ROBOTS:
        ns = rb["ns"]
        r, g, b = rb["rgb"]
        urdf_xml = xacro.process_file(
            xacro_file,
            mappings={"robot_ns": ns, "accent_r": r, "accent_g": g, "accent_b": b},
        ).toxml()

        rsp = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=ns,
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "robot_description": urdf_xml,
                    "frame_prefix": f"{ns}/",
                }
            ],
        )

        spawn = Node(
            package="ros_gz_sim",
            executable="create",
            name=f"spawn_{ns}",
            arguments=[
                "-world", "ait_campus",
                "-string", urdf_xml,
                "-name", ns,
                "-x", str(rb["x"]),
                "-y", str(rb["y"]),
                "-z", str(rb["z"]),
                "-Y", str(rb["yaw"]),
            ],
            output="screen",
        )

        static_tf = Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"map_to_{ns}_odom",
            arguments=[
                str(rb["x"]), str(rb["y"]), "0.0",
                str(rb["yaw"]), "0.0", "0.0",
                "map", f"{ns}/odom",
            ],
            parameters=[{"use_sim_time": True}],
        )

        bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name=f"bridge_{ns}",
            arguments=[
                f"/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                f"/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                f"/{ns}/odom_tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                f"/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                f"/{ns}/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
                f"/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            ],
            remappings=[(f"/{ns}/odom_tf", "/tf")],
            output="screen",
        )

        nav2_params = _render_nav2_params(nav2_template, ns)
        nav2_nodes = [
            "controller_server",
            "smoother_server",
            "planner_server",
            "behavior_server",
            "bt_navigator",
            "waypoint_follower",
        ]

        nav2_group = GroupAction([
            PushRosNamespace(ns),
            Node(
                package="nav2_controller",
                executable="controller_server",
                output="screen",
                parameters=[nav2_params],
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            Node(
                package="nav2_smoother",
                executable="smoother_server",
                name="smoother_server",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                name="behavior_server",
                output="screen",
                parameters=[nav2_params],
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[nav2_params],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "autostart": True,
                        "node_names": nav2_nodes,
                    }
                ],
            ),
        ])

        actions.extend([rsp, spawn, bridge, nav2_group])

    fleet_manager = Node(
        package="campus_fleet_sim",
        executable="fleet_charging_manager.py",
        name="fleet_charging_manager",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    vision_monitor = Node(
        package="campus_fleet_sim",
        executable="fleet_vision_monitor.py",
        name="fleet_vision_monitor",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    dashboard = Node(
        package="campus_fleet_sim",
        executable="fleet_dashboard.py",
        name="fleet_dashboard",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    actions.extend([fleet_manager, vision_monitor, dashboard])
    return LaunchDescription(actions)

import os
from datetime import datetime
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def _create_rosbag_record_action(context):
    bag_enable = LaunchConfiguration("bag_enable").perform(context).lower()
    if bag_enable not in ("1", "true", "yes", "on"):
        return []

    output_dir = LaunchConfiguration("bag_output_dir").perform(context)
    os.makedirs(output_dir, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_output = os.path.join(output_dir, f"sim_controller_{timestamp}")

    return [
        ExecuteProcess(
            cmd=[
                "ros2",
                "bag",
                "record",
                "-o",
                bag_output,
                "/boat_state",
                "/cmd_rotor",
                "/controller_ns/controller_state",
                "/planner_ns/path",
                "/controller_ns/mpc_pred_path",
                "/controller_ns/mpc_pred_markers",
            ],
            output="screen",
        )
    ]


def _create_duration_shutdown_action(context):
    duration_raw = LaunchConfiguration("duration").perform(context).strip()
    try:
        duration_sec = float(duration_raw)
    except ValueError:
        return []
    if duration_sec <= 0.0:
        return []
    return [
        TimerAction(
            period=duration_sec,
            actions=[EmitEvent(event=Shutdown(reason=f"duration={duration_sec}s elapsed"))],
        )
    ]


def generate_launch_description():
    # Prefer installed package share, but fall back to the source tree.
    pkg_path = "/root/code/src/sj_launch/"  # DO NOT REMOVE
    # Prefer installed package share, but fall back to the source tree.
    ENABLE_SHARE_DIR = False
    if ENABLE_SHARE_DIR:
        pkg_path = get_package_share_directory("sj_launch")  # UNSTABLE, DO NOT USE

    # Prefer system QT_* overrides but default to HiDPI-safe scaling.
    plotjuggler_env = {
        "QT_ENABLE_HIGHDPI_SCALING": os.environ.get("QT_ENABLE_HIGHDPI_SCALING", "1"),
        "QT_AUTO_SCREEN_SCALE_FACTOR": os.environ.get("QT_AUTO_SCREEN_SCALE_FACTOR", "1"),
    }
    if "QT_SCALE_FACTOR" in os.environ:
        plotjuggler_env["QT_SCALE_FACTOR"] = os.environ["QT_SCALE_FACTOR"]
    if "QT_SCREEN_SCALE_FACTORS" in os.environ:
        plotjuggler_env["QT_SCREEN_SCALE_FACTORS"] = os.environ["QT_SCREEN_SCALE_FACTORS"]

    plotjuggler_layout = os.path.join(pkg_path, "plot_juggler", "6dof.xml")

    default_config_path = os.path.join(pkg_path, "config", "sim_controller_params_6dof.yaml")
    config_path = LaunchConfiguration("config")

    sim_node = Node(
        package="sj_sim",
        namespace="sim_ns",
        executable="sim_node",
        name="sim_node",
        parameters=[config_path, {"config_path": config_path}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "path_type",
            default_value="CHALLENGE",
            description=(
                "Planner path type "
                "(CHALLENGE, CIRCLE, SQUARE_SINUS, STRAIGHT, SQUIRCLE, COMPLEX)."
            ),
        ),
        DeclareLaunchArgument(
            "config",
            default_value=default_config_path,
            description="Path to simulator/controller YAML config.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz visualization node.",
        ),
        DeclareLaunchArgument(
            "plotjuggler",
            default_value="false",
            description="Launch PlotJuggler visualization node.",
        ),
        DeclareLaunchArgument(
            "duration",
            default_value="0",
            description="Auto-shutdown after N seconds. Set <=0 to disable.",
        ),
        DeclareLaunchArgument(
            "bag_enable",
            default_value="true",
            description="Enable rosbag recording.",
        ),
        DeclareLaunchArgument(
            "bag_output_dir",
            default_value="/root/code/artifacts/rosbags",
            description="Directory for rosbag outputs.",
        ),
        Node(
            package="sj_controller",
            namespace="controller_ns",
            executable="controller_node",
            name="controller_node",
            parameters=[config_path, {"config_path": config_path}],
        ),
        TimerAction(
            period=3.0,
            actions=[sim_node],
        ),
        Node(
            package="sj_planner",
            namespace="planner_ns",
            executable="planner_node",
            name="planner_node",
            parameters=[
                config_path,
                {"config_path": config_path},
                {"path_type": LaunchConfiguration("path_type")},
            ],
        ),
        Node(
            package="sj_viz",
            namespace="viz_ns",
            executable="viz_node",
            name="viz_node",
            parameters=[config_path],
        ),
        Node(
            package="sj_viz",
            namespace="viz_ns",
            executable="tf_node",
            name="tf_node",
            parameters=[config_path],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", os.path.join(pkg_path, "rviz", "6dof.rviz")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        Node(
            package="plotjuggler",
            executable="plotjuggler",
            name="plotjuggler",
            output="screen",
            arguments=["-l", plotjuggler_layout],
            additional_env=plotjuggler_env,
            condition=IfCondition(LaunchConfiguration("plotjuggler")),
        ),
        OpaqueFunction(function=_create_duration_shutdown_action),
        OpaqueFunction(function=_create_rosbag_record_action),
    ])

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "state_directory",
            default_value="/nvme/sunrise/manda_cpy/runtime/pose_memory"),
        DeclareLaunchArgument("save_period", default_value="0.5"),
        DeclareLaunchArgument("cleanup_period", default_value="60.0"),
        DeclareLaunchArgument("amcl_node", default_value="/amcl"),
        DeclareLaunchArgument("pose_topic", default_value="/amcl_pose"),
        DeclareLaunchArgument("initialpose_topic", default_value="/initialpose"),
        DeclareLaunchArgument("scan_topic", default_value=""),
        DeclareLaunchArgument("map_topic", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="pose_memory", executable="pose_memory", output="screen",
            parameters=[{
                "state_directory": LaunchConfiguration("state_directory"),
                "save_period": ParameterValue(LaunchConfiguration("save_period"), value_type=float),
                "cleanup_period": ParameterValue(LaunchConfiguration("cleanup_period"), value_type=float),
                "amcl_node": LaunchConfiguration("amcl_node"),
                "pose_topic": LaunchConfiguration("pose_topic"),
                "initialpose_topic": LaunchConfiguration("initialpose_topic"),
                "scan_topic": ParameterValue(LaunchConfiguration("scan_topic"), value_type=str),
                "map_topic": ParameterValue(LaunchConfiguration("map_topic"), value_type=str),
                "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
            }],
        ),
    ])

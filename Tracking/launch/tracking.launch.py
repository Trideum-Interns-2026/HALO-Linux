"""Start Tracking. The camera pitch parameter describes the mount relative to the vehicle, or
relative to the gimbal when gimbal_attitude_topic is set."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("camera_pitch_deg", default_value="0.0"),
        DeclareLaunchArgument("gimbal_attitude_topic", default_value=""),
        Node(
            package="tracking",
            executable="tracking_node",
            name="tracking",
            output="screen",
            parameters=[{
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "camera_pitch_deg": ParameterValue(
                    LaunchConfiguration("camera_pitch_deg"), value_type=float),
                "gimbal_attitude_topic": ParameterValue(
                    LaunchConfiguration("gimbal_attitude_topic"), value_type=str),
            }],
        ),
    ])

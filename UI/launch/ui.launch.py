"""Start the UI bridge node.
api_url:=http://HOST:8000/api/telemetry points the bridge at a web API that is not on localhost
(for example in another container). use_sim_time:=true is optional: the bridge counts input age
from arrival, so it works either way."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("api_url", default_value="http://127.0.0.1:8000/api/telemetry"),
        DeclareLaunchArgument("battery_status_topic",
                              default_value="/fmu/out/battery_status_v1"),
        DeclareLaunchArgument("vehicle_status_topic",
                              default_value="/fmu/out/vehicle_status_v4"),
        DeclareLaunchArgument("land_detected_topic",
                              default_value="/fmu/out/vehicle_land_detected"),
        DeclareLaunchArgument("camera_topic",
                              default_value="/perception/debug_image/compressed"),
        DeclareLaunchArgument("camera_api_url",
                              default_value="http://127.0.0.1:8000/api/camera/frame"),
        DeclareLaunchArgument("camera_post_rate_hz", default_value="10.0"),
        Node(
            package="ui",
            executable="ui_bridge",
            name="ui_bridge",
            output="screen",
            parameters=[{
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "api_url": LaunchConfiguration("api_url"),
                "battery_status_topic": LaunchConfiguration("battery_status_topic"),
                "vehicle_status_topic": LaunchConfiguration("vehicle_status_topic"),
                "land_detected_topic": LaunchConfiguration("land_detected_topic"),
                "camera_topic": LaunchConfiguration("camera_topic"),
                "camera_api_url": LaunchConfiguration("camera_api_url"),
                "camera_post_rate_hz": ParameterValue(
                    LaunchConfiguration("camera_post_rate_hz"), value_type=float),
            }],
        ),
    ])

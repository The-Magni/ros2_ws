from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="lidar_pubsub",
                executable="lidar_pubsub",
                remappings=[
                    ("/points", "/wamv/sensors/lidars/lidar_wamv_front_sensor/points")
                ],
            ),
        ]
    )

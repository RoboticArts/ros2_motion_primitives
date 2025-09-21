from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('ros2_motion_primitives'),
        'config',
        'motion_primitivies'
    ])

    return LaunchDescription([
        Node(
            package="ros2_motion_primitives",
            executable="motion_primitives",
            name="motion_primitives_node",
            parameters=[config]
        )
    ])

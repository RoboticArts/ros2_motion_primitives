from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from launch.actions import GroupAction

def generate_launch_description():

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim",
            default_value="true",
            description="Enable simulation"
        )
    )
    
    use_sim = LaunchConfiguration("use_sim")

    config = PathJoinSubstitution([
        FindPackageShare('ros2_motion_primitives'),
        'config',
        'motion_primitives.yaml'
    ])

    motion_primitives = Node(
        package="ros2_motion_primitives",
        executable="motion_primitives",
        name="motion_primitives_node",
        parameters=[config, {'use_sim_time': use_sim}],
    )

    lifecycle_manager_motion_primitives = Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_motion_primitives',
            output='screen',
            parameters=[
                {
                    'use_sim_time': use_sim,
                    'autostart': True,
                    #'bond_timeout': 10.0, 
                    'node_names': [
                        'motion_primitives_node',
                    ]
                }
            ]
        )


    group = GroupAction([
        motion_primitives,
        lifecycle_manager_motion_primitives
    ])

    return LaunchDescription(declared_arguments + [group])
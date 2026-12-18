from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_ns = LaunchConfiguration('robot_name')
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_name', default_value='lolo',
            description='Namespace the simulator runs in'),
        DeclareLaunchArgument(
            'mode', default_value='sim',
            description="'sim': publish sensor messages directly. "
                        "'hardware': feed the hardware drivers over UDP/TCP/raw topics"),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation (/clock) time'),

        Node(
            package='fake_lolo',
            executable='fake_lolo',
            name='fake_lolo',
            namespace=robot_ns,
            output='screen',
            parameters=[{
                'robot_name': robot_ns,
                'mode': mode,
                'use_sim_time': use_sim_time,
            }],
        ),
    ])

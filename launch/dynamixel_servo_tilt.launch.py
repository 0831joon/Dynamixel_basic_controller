from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    ids = DeclareLaunchArgument('ids', default_value='[11,12,13,14,15,16]')
    dev = DeclareLaunchArgument('dev', default_value='/dev/ttyUSB1')

    return LaunchDescription([
        ids, dev,
        Node(
            package='dynamixel_test_ctrl',                     # 패키지명
            executable='dynamixel_servo_tilt',                 # setup.py console_scripts 이름
            name='dynamixel_servo_tilt',
            output='screen',
            parameters=[{
                'ids': LaunchConfiguration('ids'),
                'dev': LaunchConfiguration('dev'),
            }]
        )
    ])

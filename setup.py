from setuptools import setup

package_name = 'dynamixel_test_ctrl'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # ament index resource marker
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        # package.xml
        ('share/' + package_name, ['package.xml']),
        # launch files
        ('share/' + package_name + '/launch', ['launch/main.launch.py']),
        ('share/' + package_name + '/launch', ['launch/dynamixel_servo_tilt.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kyj',
    maintainer_email='kyj@example.com',
    description='Dynamixel ROS2 control and GUI integration',
    license='MIT',
    entry_points={
        'console_scripts': [
            'master_node = dynamixel_test_ctrl.dynamixel_master_node:main',
            'gui_node = dynamixel_test_ctrl.dynamixel_gui_node:main',
            'dynamixel_servo_tilt = dynamixel_test_ctrl.dynamixel_servo_tilt_node:main',
        ],
    },
)

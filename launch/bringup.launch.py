import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, AppendEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    # File Paths
    urdf_path = '/home/mos24/ros2_ws/src/WALLED/urdf/WALLED.urdf'
    compiled_urdf_path = '/home/mos24/ros2_ws/src/WALLED/urdf/WALLED_compiled.urdf'

    # Auto-compile xacro
    os.system(f'xacro {urdf_path} > {compiled_urdf_path}')

    with open(compiled_urdf_path, 'r') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        # JAZZY FIX: Tell Gazebo where to find the ROS 2 plugins
        AppendEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value='/opt/ros/jazzy/lib'
        ),

        ExecuteProcess(cmd=['gz', 'sim', 'empty.sdf', '-r'], output='screen'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-file', compiled_urdf_path, '-name', 'walled_bot'],
            output='screen'
        ),

        # THE BRIDGE FIX: Adding the /clock topic so the AI team has a synced stopwatch
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
                '/camera/image_raw@sensor_msgs/msg/Image@gz.msgs.Image',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
            ],
            output='screen'
        ),

        # THE SPAWNER FIX: Forcing the motors to use the bridged clock
        Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster', '--ros-args', '-p', 'use_sim_time:=true']),
        Node(package='controller_manager', executable='spawner', arguments=['left_arm_controller', '--ros-args', '-p', 'use_sim_time:=true']),
        Node(package='controller_manager', executable='spawner', arguments=['right_arm_controller', '--ros-args', '-p', 'use_sim_time:=true']),
    ])
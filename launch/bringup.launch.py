import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import ExecuteProcess, AppendEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('WALLED')
    
    # Locate the workspace's 'share' folder to resolve package:// meshes
    workspace_share = os.path.join(get_package_prefix('WALLED'), 'share')
    
    urdf_path = os.path.join(pkg_share, 'urdf', 'WALLED.urdf')
    compiled_urdf_path = '/tmp/WALLED_compiled.urdf'

    # Relative path for the virtual environment
    virtual_env_path = os.path.join(pkg_share, 'urdf', 'virtual_environment.urdf')

    # Auto-compile xacro
    os.system(f'xacro {urdf_path} > {compiled_urdf_path}')

    with open(compiled_urdf_path, 'r') as infp:
        robot_desc = infp.read()

    return LaunchDescription([
        AppendEnvironmentVariable(
            name='GZ_SIM_SYSTEM_PLUGIN_PATH',
            value='/opt/ros/jazzy/lib'
        ),
        
        # --- THE RESOURCE FIX ---
        # Tells Gazebo where to search for the .STL mesh files
        AppendEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=workspace_share
        ),

        ExecuteProcess(cmd=['gz', 'sim', 'empty.sdf', '-r'], output='screen'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
        ),

        # --- THE SPAWNER FIX ---
        # Spawn using the ROS topic instead of the raw file
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'walled_bot'],
            output='screen'
        ),

        # --- VIRTUAL TARGETS SPAWNER ---
        # Spawn the virtual environment directly from the relative file path
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-file', virtual_env_path, '-name', 'virtual_targets'],
            output='screen'
        ),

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

        Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster', '--ros-args', '-p', 'use_sim_time:=true']),
        Node(package='controller_manager', executable='spawner', arguments=['left_arm_controller', '--ros-args', '-p', 'use_sim_time:=true']),
        Node(package='controller_manager', executable='spawner', arguments=['right_arm_controller', '--ros-args', '-p', 'use_sim_time:=true']),
    ])
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# 시뮬레이션(Gazebo) 런처


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_mission')
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'warehouse.sdf')
    rviz_file = os.path.join(pkg_share, 'rviz', 'sim.rviz')
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)
    gz_launch = os.path.join(get_package_share_directory(
        'ros_gz_sim'), 'launch', 'gz_sim.launch.py')

    return LaunchDescription([
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(
            get_package_prefix('realsense2_description'), 'share')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(gz_launch), launch_arguments={'gz_args': '-r ' + world_file}.items(),
                                 ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'mission_robot', '-z', '0.11'],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                '/upper/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/upper/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/upper/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/left/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/left/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/right/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/right/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            parameters=[{'use_sim_time': True}],
        ),
    ])

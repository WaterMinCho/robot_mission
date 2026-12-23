import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 설치된 패키지 기준으로 파일 경로를 찾음.
    share = get_package_share_directory('robot_mission')
    xacro_file = os.path.join(share, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(share, 'worlds', 'warehouse.sdf')
    rviz_file = os.path.join(share, 'rviz', 'sim.rviz')
    gz_launch = os.path.join(
        get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py'
    )

    # 실행 인자. 값을 생략하면 창고의 작업자와 같은 통로에 로봇을 생성함.
    spawn_y_arg = DeclareLaunchArgument(
        'spawn_y', default_value='-0.9', description='로봇 시작 위치 Y (m)'
    )
    spawn_z_arg = DeclareLaunchArgument(
        'spawn_z', default_value='0.235', description='로봇 시작 높이 Z (m). 현재 바닥에서 1cm 여유'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true', choices=['true', 'false'], description='RViz 실행 여부'
    )
    gz_flags_arg = DeclareLaunchArgument(
        'gz_flags', default_value='-r', description='월드 경로 앞에 붙일 Gazebo 실행 옵션'
    )

    arm_arg = DeclareLaunchArgument(
        'arm', default_value='own', choices=['own', 'omx'],
        description='own은 직접 만든 팔, omx는 OpenMANIPULATOR-X'
    )

    # RealSense와 OpenMANIPULATOR-X의 메시를 Gazebo에서 찾을 수 있도록 실행 전에 경로를 추가함.
    sensor_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH', os.path.join(get_package_prefix('realsense2_description'), 'share')
    )
    omx_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(get_package_prefix('open_manipulator_description'), 'share')
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': [LaunchConfiguration('gz_flags'), ' ', world_file]}.items(),
    )

    # URDF가 YAML로 해석되지 않도록 문자열로 전달함.
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' arm:=', LaunchConfiguration('arm')]), value_type=str
    )
    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description', '-name', 'mission_robot',
            '-y', LaunchConfiguration('spawn_y'),
            '-z', LaunchConfiguration('spawn_z'),
        ],
    )

    # 네 카메라에서 세 종류의 메시지를 받음. 점군은 전방만 연결함.
    bridge_topics = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/arm/yaw@std_msgs/msg/Float64]gz.msgs.Double',
        '/arm/shoulder@std_msgs/msg/Float64]gz.msgs.Double',
        '/arm/elbow@std_msgs/msg/Float64]gz.msgs.Double',
        '/arm/wrist@std_msgs/msg/Float64]gz.msgs.Double',
    ]
    for camera_id in ('camera', 'upper', 'left', 'right'):
        bridge_topics.extend([
            f'/{camera_id}/image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'/{camera_id}/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'/{camera_id}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])
        if camera_id == 'camera':
            bridge_topics.append(
                '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
            )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_topics,
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        spawn_y_arg,
        spawn_z_arg,
        use_rviz_arg,
        gz_flags_arg,
        arm_arg,
        sensor_path,
        omx_path,
        gazebo,
        state_publisher,
        spawn_robot,
        bridge,
        rviz,
    ])

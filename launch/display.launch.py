import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # install폴더 안에서 이 패키지의 파일 위치를 찾아줌
    pkg_share = get_package_share_directory('robot_mission')
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    rviz_file = os.path.join(pkg_share, 'rviz', 'display.rviz')
    # 런치가 켜질 때 xacro명령 돌려서 설계도를 URDF로 변환하여 ParameterValue가 해당 결과를 문자열(str) 그대로 넘겨줌.(일종의 파싱)
    # ParameterValue가 없으면 런치가 URDF를 YAML로 풀어 읽다가 실패함.
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file, ' arm:=', LaunchConfiguration('arm')]), value_type=str
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=rviz_file,
        description='모델 확인용 RViz 설정 파일 경로',
    )

    arm_arg = DeclareLaunchArgument(
        'arm', default_value='own', choices=['own', 'omx'],
        description='own은 직접 만든 팔, omx는 OpenMANIPULATOR-X',
    )

    state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    # 모델 확인 중에는 슬라이더가 네 바퀴의 각도를 /joint_states로 보냄.
    joint_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
    )

    return LaunchDescription([
        rviz_config_arg,
        arm_arg,
        state_publisher,
        joint_gui,
        rviz,
    ])

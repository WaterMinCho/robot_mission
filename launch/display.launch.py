import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # install폴더 안에서 이 패키지의 파일 위치를 찾아줌
    pkg_share = get_package_share_directory('robot_mission')
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    rviz_file = os.path.join(pkg_share, 'rviz', 'display.rviz')
    # 런치가 켜질 때 xacro명령 돌려서 설계도를 URDF로 변환하여 ParameterValue가 해당 결과를 문자열(str) 그대로 넘겨줌.(일종의 파싱)
    # ParameterValue가 없으면 런치가 URDF를 YAML로 풀어 읽다가 실패함.
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    return LaunchDescription([
        # 프로그램이 두개 돌아감.(robot_state_publisher, rviz2)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            # robot_state_publisher를 킬 때 설계도 글을 넘김.(웹으로 따지면 로컬서버나 서버 켰을 때 값을 넘기는 것과 같음.)
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            # RViz를 킬 때 저장해 둔 화면 설정 파일을 읽게 함.
            arguments=['-d', rviz_file],
        ),
    ])

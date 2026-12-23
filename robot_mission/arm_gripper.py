"""집게를 열거나 닫고 벌어진 폭을 출력함."""
# 실행: ros2 run robot_mission arm_gripper open (닫을 때는 close)
import sys

import rclpy
from robot_mission.arm_goto import ArmGoto


def main():
    if sys.argv[1:] not in (['open'], ['close']):
        sys.exit('사용법: ros2 run robot_mission arm_gripper open 또는 close')
    rclpy.init()
    print(f'벌어진 폭: {1000 * ArmGoto().grip(sys.argv[1]):.1f}mm')
    rclpy.shutdown()

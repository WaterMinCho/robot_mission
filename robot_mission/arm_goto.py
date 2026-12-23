"""팔 끝을 목표점으로 보냈다가 원위치로 되돌림."""
# 실행: ros2 run robot_mission arm_goto X Y Z (차체 중심 base_link 기준, m)
import math
import sys
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

NAMES = ('yaw', 'shoulder', 'elbow')
TOLERANCE = 0.003  # 도착으로 볼 관절 오차(rad). 약 0.17도임.
HOLD = 2.0         # 목표점에서 멈춰 있는 시간(초)


def solve(target, shoulder_xyz, upper, fore):
    """역기구학: 팔 끝이 target에 오도록 세 관절 각도(rad)를 계산함."""
    x, y, z = (t - s for t, s in zip(target, shoulder_xyz))
    reach = math.hypot(x, y)
    cos_elbow = (reach**2 + z**2 - upper**2 - fore**2) / (2 * upper * fore)
    if abs(cos_elbow) > 1:
        raise ValueError('팔 길이로 닿지 않는 거리임')
    elbow = math.acos(cos_elbow)
    lean = math.atan2(fore * math.sin(elbow), upper + fore * math.cos(elbow))
    return math.atan2(y, x), math.atan2(reach, z) - lean, elbow


def tip(angles, shoulder_xyz, upper, fore):
    """정기구학: 관절 각도로 팔 끝 위치를 거꾸로 계산해 검산함."""
    yaw, shoulder, elbow = angles
    reach = upper * math.sin(shoulder) + fore * math.sin(shoulder + elbow)
    height = upper * math.cos(shoulder) + fore * math.cos(shoulder + elbow)
    offset = (reach * math.cos(yaw), reach * math.sin(yaw), height)
    return [s + o for s, o in zip(shoulder_xyz, offset)]


class ArmGoto(Node):
    """URDF에서 팔 치수를 읽고 세 관절에 목표 각도를 보냄."""

    def __init__(self):
        super().__init__('arm_goto')
        self.urdf = None
        self.angles = None
        # robot_state_publisher가 처음에 한 번 보낸 URDF를 나중에 켜도 받을 수 있게 함.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.on_urdf, latched)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.pubs = [self.create_publisher(Float64, f'/arm/{name}', 10) for name in NAMES]

    def on_urdf(self, msg):
        self.urdf = ET.fromstring(msg.data)

    def on_joints(self, msg):
        position = dict(zip(msg.name, msg.position))
        self.angles = [position[f'arm_{name}_joint'] for name in NAMES]

    def read_arm(self):
        """치수, 관절 한계, 원위치를 URDF에서 읽음. 값은 properties.xacro 한 곳에서 고침."""
        joints = {j.get('name'): j for j in self.urdf.findall('joint')}
        xyz = [[float(v) for v in joints[f'arm_{name}_joint'].find('origin').get('xyz').split()]
               for name in (*NAMES, 'tip')]
        shoulder_xyz = [a + b for a, b in zip(xyz[0], xyz[1])]
        size = (shoulder_xyz, xyz[2][2], xyz[3][2])
        limits = [joints[f'arm_{name}_joint'].find('limit') for name in NAMES]
        limits = [(float(v.get('lower')), float(v.get('upper'))) for v in limits]
        plugins = {p.findtext('joint_name'): p for p in self.urdf.iter('plugin')}
        home = [float(plugins[f'arm_{name}_joint'].findtext('initial_position'))
                for name in NAMES]
        return size, limits, home

    def move(self, goal, timeout=15.0):
        """세 관절이 모두 목표 각도에 올 때까지 명령을 보내며 기다림."""
        end = time.monotonic() + timeout
        while max(abs(a - g) for a, g in zip(self.angles, goal)) > TOLERANCE:
            if time.monotonic() > end:
                raise TimeoutError('제한 시간 안에 목표 각도에 도착하지 못함')
            for pub, angle in zip(self.pubs, goal):
                pub.publish(Float64(data=angle))
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    if len(sys.argv) < 4:
        sys.exit('사용법: ros2 run robot_mission arm_goto X Y Z')
    target = [float(v) for v in sys.argv[1:4]]
    rclpy.init()
    node = ArmGoto()
    while node.urdf is None or node.angles is None:
        rclpy.spin_once(node)
    size, limits, home = node.read_arm()
    goal = solve(target, *size)
    print('관절 목표(도): ', [round(math.degrees(a), 2) for a in goal])
    for name, angle, (lower, upper) in zip(NAMES, goal, limits):
        if not lower <= angle <= upper:
            sys.exit(f'{name} 관절의 한계를 벗어남. 움직이지 않음')
    node.move(goal)
    end = time.monotonic() + HOLD
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    reached = tip(node.angles, *size)
    print('도착 위치(m): ', [round(v, 4) for v in reached],
          f'오차 {1000 * math.dist(reached, target):.2f}mm')
    node.move(home)
    print('원위치로 돌아옴')
    rclpy.shutdown()

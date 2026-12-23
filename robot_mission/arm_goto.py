"""팔 끝을 목표점으로 보냈다가 원위치로 되돌림."""
# 실행: ros2 run robot_mission arm_goto X Y Z (차체 중심 base_link 기준, m)
import math
import sys
import time
import xml.etree.ElementTree as ET

import PyKDL as kdl
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

NAMES = ('yaw', 'shoulder', 'elbow', 'wrist')  # wrist는 가져온 팔에만 있음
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


def make_chain(joints, end):
    """base_link에서 end까지 이어지는 관절을 PyKDL 사슬로 옮김."""
    above = {j.find('child').get('link'): j for j in joints.values()}
    path = []
    while end != 'base_link':
        path.insert(0, above[end])
        end = above[end].find('parent').get('link')
    chain = kdl.Chain()
    for joint in path:
        xyz, rpy = (numbers(joint.find('origin').get(key, '0 0 0')) for key in ('xyz', 'rpy'))
        frame = kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))
        moving = kdl.Joint()
        if joint.get('type') != 'fixed':
            axis = kdl.Vector(*numbers(joint.find('axis').get('xyz')))
            moving = kdl.Joint(frame.p, frame.M * axis, kdl.Joint.RotAxis)
        chain.addSegment(kdl.Segment(moving, frame))
    return chain


def solve_kdl(target, chain):
    """역기구학: 가져온 팔은 PyKDL로 풂. 집게의 방향은 정하지 않고 위치만 맞춤."""
    start = kdl.JntArray(chain.getNrOfJoints())
    # 받침을 목표점 쪽으로 돌린 자세에서 계산을 시작함. 앞의 두 조각은 고정대와 받침 회전축임.
    base = kdl.Frame()
    kdl.ChainFkSolverPos_recursive(chain).JntToCart(start, base, 2)
    start[0] = math.atan2(target[1] - base.p[1], target[0] - base.p[0])
    solver = kdl.ChainIkSolverPos_LMA(chain, [1, 1, 1, 0, 0, 0])
    goal = kdl.JntArray(chain.getNrOfJoints())
    if solver.CartToJnt(start, kdl.Frame(kdl.Vector(*target)), goal) < 0:
        raise ValueError('팔 길이로 닿지 않는 거리임')
    return list(goal)


def tip_kdl(angles, chain):
    """정기구학: PyKDL로 가져온 팔의 끝 위치를 계산함."""
    joints, end = kdl.JntArray(len(angles)), kdl.Frame()
    for i, angle in enumerate(angles):
        joints[i] = angle
    kdl.ChainFkSolverPos_recursive(chain).JntToCart(joints, end)
    return list(end.p)


def numbers(text):
    """'0 0 1'처럼 띄어 쓴 숫자를 리스트로 바꿈."""
    return [float(v) for v in text.split()]


class ArmGoto(Node):
    """URDF에서 어느 팔인지와 치수를 읽고 각 관절에 목표 각도를 보냄."""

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
        plugins = {p.findtext('topic'): p for p in self.urdf.iter('plugin')}
        plugins = [plugins[f'/arm/{name}'] for name in NAMES if f'/arm/{name}' in plugins]
        self.names = [p.findtext('joint_name') for p in plugins]
        self.home = [float(p.findtext('initial_position')) for p in plugins]

    def on_joints(self, msg):
        if self.urdf is not None:
            position = dict(zip(msg.name, msg.position))
            self.angles = [position[name] for name in self.names]

    def read_arm(self):
        """팔에 맞는 계산 함수, 치수, 관절 한계를 URDF에서 고름."""
        joints = {j.get('name'): j for j in self.urdf.findall('joint')}
        limits = [joints[name].find('limit') for name in self.names]
        limits = [(float(v.get('lower')), float(v.get('upper'))) for v in limits]
        if 'arm_tip_joint' not in joints:
            return solve_kdl, tip_kdl, (make_chain(joints, 'arm_end_effector_link'),), limits
        xyz = [numbers(joints[name].find('origin').get('xyz'))
               for name in (*self.names, 'arm_tip_joint')]
        shoulder_xyz = [a + b for a, b in zip(xyz[0], xyz[1])]
        return solve, tip, (shoulder_xyz, xyz[2][2], xyz[3][2]), limits

    def move(self, goal, timeout=15.0):
        """모든 관절이 목표 각도에 올 때까지 명령을 보내며 기다림."""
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
    find_angles, find_tip, size, limits = node.read_arm()
    goal = find_angles(target, *size)
    print('관절 목표(도): ', [round(math.degrees(a), 2) for a in goal])
    for name, angle, (lower, upper) in zip(NAMES, goal, limits):
        if not lower <= angle <= upper:
            sys.exit(f'{name} 관절의 한계를 벗어남. 움직이지 않음')
    node.move(goal)
    end = time.monotonic() + HOLD
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    reached = find_tip(node.angles, *size)
    print('도착 위치(m): ', [round(v, 4) for v in reached],
          f'오차 {1000 * math.dist(reached, target):.2f}mm')
    node.move(node.home)
    print('원위치로 돌아옴')
    rclpy.shutdown()

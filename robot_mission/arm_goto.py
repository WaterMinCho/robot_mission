"""팔 끝을 목표점까지 보냈다가 원위치로 돌아옴."""
# 실행: ros2 run robot_mission arm_goto X Y Z [집게 기울기]
# X Y Z는 base_link 기준(m). 기울기(도)는 0이면 수평, 90이면 바로 아래.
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

NAMES = ('yaw', 'shoulder', 'elbow', 'wrist', 'hand_yaw', 'hand_roll')  # 뒤의 2개는 omy에만 있음
TOLERANCE = 0.003  # 관절 오차(rad)가 이보다 작으면 도착한 걸로 봄
START = (0, -30, 90, -60, 90, 0)  # omy 역기구학 계산에 처음 넣는 자세(도)
PAD = 0.004        # omy 손가락의 둘째 관절에서 안쪽 면까지 거리(m). 메시 파일에서 확인함
HOLD = 2.0         # 목표점에서 멈춰 있는 시간(초)
MARGIN = 0.05      # 팔이 차에 안 닿게 띄우는 거리(m)
TILTS = sorted(range(90, -91, -15), key=abs)  # 기울기를 안 주면 0, 15, -15, 30도 순서로 시도함


def solve(target, tilt, shoulder_xyz, upper, fore, hand):
    """직접 만든 팔의 역기구학(목표점 -> 관절 각도). 팔꿈치 각도는 코사인 법칙으로 구함."""
    x, y, z = (t - s for t, s in zip(target, shoulder_xyz))
    reach = math.hypot(x, y) - hand * math.cos(tilt)
    z += hand * math.sin(tilt)
    cos_elbow = (reach**2 + z**2 - upper**2 - fore**2) / (2 * upper * fore)
    if abs(cos_elbow) > 1:
        return None
    elbow = math.acos(cos_elbow)
    lean = math.atan2(fore * math.sin(elbow), upper + fore * math.cos(elbow))
    shoulder = math.atan2(reach, z) - lean
    # 어깨 + 팔꿈치 + 손목 = 90도 + tilt가 되게 손목 각도를 정함.
    return [math.atan2(y, x), shoulder, elbow, math.pi / 2 + tilt - shoulder - elbow]


def tip(angles, shoulder_xyz, upper, fore, hand):
    """직접 만든 팔의 정기구학(관절 각도 -> 팔 끝 위치)."""
    yaw, *bends = angles
    lean = reach = height = 0
    for bend, length in zip(bends, (upper, fore, hand)):
        lean += bend
        reach += length * math.sin(lean)
        height += length * math.cos(lean)
    offset = (reach * math.cos(yaw), reach * math.sin(yaw), height)
    return [s + o for s, o in zip(shoulder_xyz, offset)]


def make_chain(joints, end):
    """URDF에서 base_link부터 end까지의 관절을 모아 PyKDL Chain을 만듦."""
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


def solve_kdl(target, tilt, chain, start):
    """omy의 역기구학. 관절이 6개라 직접 풀지 않고 PyKDL을 씀."""
    # START에서 yaw만 목표점 쪽으로 돌려서 넣음. segment 0은 팔을 차에 붙인 arm_mount_joint임.
    mount = chain.getSegment(0).getFrameToTip().p
    yaw = math.atan2(target[1] - mount[1], target[0] - mount[0])
    pose = kdl.Frame(kdl.Rotation.RPY(0, tilt, yaw), kdl.Vector(*target))
    goal = kdl.JntArray(len(start))
    solver = kdl.ChainIkSolverPos_LMA(chain)
    found = solver.CartToJnt(joint_array([yaw, *start[1:]]), pose, goal) >= 0
    return list(goal) if found else None


def tip_kdl(angles, chain, start, count=-1):
    """omy의 정기구학. count를 주면 앞에서부터 그 개수만큼만 계산함."""
    end = kdl.Frame()
    kdl.ChainFkSolverPos_recursive(chain).JntToCart(joint_array(angles), end, count)
    return list(end.p)


def joint_array(angles):
    joints = kdl.JntArray(len(angles))
    for i, angle in enumerate(angles):
        joints[i] = angle
    return joints


def numbers(text):
    """'0 0 1'을 [0.0, 0.0, 1.0]으로 바꿈."""
    return [float(v) for v in text.split()]


class ArmGoto(Node):
    """URDF를 읽어 어느 팔인지 알아내고, 관절마다 목표 각도를 보내는 노드."""

    def __init__(self):
        super().__init__('arm_goto')
        self.names = None
        self.angles = None
        # robot_description은 처음에 한 번만 발행됨. 이 노드를 나중에 켜도 받으려면 TRANSIENT_LOCAL이 필요함.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.on_urdf, latched)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.pubs = [self.create_publisher(Float64, f'/arm/{name}', 10) for name in NAMES]
        self.grip_pub = self.create_publisher(Float64, '/arm/gripper', 10)
        while self.angles is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def on_urdf(self, msg):
        """URDF에서 팔 치수, 관절 한계, 원위치를 읽고 팔에 맞는 계산 함수를 고름."""
        urdf = ET.fromstring(msg.data)
        joints = {j.get('name'): j for j in urdf.findall('joint')}
        self.origins = {name: numbers(j.find('origin').get('xyz'))
                        for name, j in joints.items() if j.find('origin') is not None}
        plugins = {}
        for plugin in urdf.iter('plugin'):
            plugins.setdefault(plugin.findtext('topic'), []).append(plugin)
        arm = [plugins[f'/arm/{name}'][0] for name in NAMES if f'/arm/{name}' in plugins]
        self.home = [float(p.findtext('initial_position')) for p in arm]
        self.fingers = [p.findtext('joint_name') for p in plugins['/arm/gripper']]
        self.names = [p.findtext('joint_name') for p in arm]
        limits = [joints[name].find('limit') for name in (*self.names, self.fingers[0])]
        *self.limits, ends = [(float(v.get('lower')), float(v.get('upper'))) for v in limits]
        body = numbers(urdf.find("link[@name='base_link']/collision/geometry/box").get('size'))
        tire = urdf.find("link[@name='front_left_wheel']/collision/geometry/cylinder")
        body[1] = 2 * self.origins['front_left_wheel_joint'][1] + float(tire.get('length'))
        self.body = [size / 2 + MARGIN for size in body]  # 폭에는 바퀴도 포함됨
        self.own = 'arm_yaw_joint' in joints
        if self.own:
            yaw, shoulder, elbow, wrist, hand = [
                self.origins[name] for name in (*self.names, 'arm_tip_joint')]
            self.size = ([a + b for a, b in zip(yaw, shoulder)], elbow[2], wrist[2], hand[2])
            self.solve, self.tip = solve, tip
            self.grip_ends = {'close': ends[0], 'open': ends[1]}
        else:
            self.size = (make_chain(joints, 'arm_tip'), [math.radians(a) for a in START])
            self.solve, self.tip = solve_kdl, tip_kdl
            self.grip_ends = {'open': ends[0], 'close': ends[1]}  # omy는 0도에서 열려 있음

    def on_joints(self, msg):
        if self.names is not None:
            position, speed = (dict(zip(msg.name, v)) for v in (msg.position, msg.velocity))
            self.angles = [position[name] for name in self.names]
            self.grip_at = [position[name] for name in self.fingers]
            self.grip_speed = max(abs(speed[name]) for name in self.fingers)
            # 시뮬레이션 시각(초). 컴퓨터 시각을 쓰면 시뮬레이션이 느릴 때 도착하기 전에 timeout이 걸림.
            self.now = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec

    def plan(self, target, tilt=None):
        """관절 한계 안이고 팔이 차에 안 닿는 자세를 찾아 기울기(도)와 관절 각도를 돌려줌."""
        for tilt in TILTS if tilt is None else [tilt]:
            angles = self.solve(target, math.radians(tilt), *self.size)
            if not angles or any(not a <= v <= b for v, (a, b) in zip(angles, self.limits)):
                continue
            if all(any(abs(v) > size for v, size in zip(point, self.body))
                   for point in [target, *self.bends(angles)]):
                return tilt, angles
        sys.exit('닿는 자세가 없음. 움직이지 않음')

    def bends(self, angles):
        """차에 닿는지 볼 관절 위치를 계산함. 직접 만든 팔은 팔꿈치와 손목, omy는 shoulder부터 hand_roll까지 5개."""
        if self.own:
            shoulder_xyz, upper, fore, _ = self.size
            return [tip(angles, shoulder_xyz, upper, length, 0) for length in (0, fore)]
        return [tip_kdl(angles, *self.size, count) for count in range(3, 8)]

    def move(self, goal, timeout=15.0):
        """모든 관절이 목표 각도에 도착할 때까지 명령을 계속 보냄."""
        end = self.now + timeout
        while max(abs(a - g) for a, g in zip(self.angles, goal)) > TOLERANCE:
            if self.now > end:
                raise TimeoutError('제한 시간 안에 목표 각도에 도착하지 못함')
            for pub, angle in zip(self.pubs, goal):
                pub.publish(Float64(data=angle))
            rclpy.spin_once(self, timeout_sec=0.05)

    def grip(self, goal):
        """집게를 움직이고, 손가락이 멈추면 벌어진 폭(m)을 돌려줌. goal은 'open', 'close' 또는 폭(m)."""
        goal = self.grip_ends[goal] if goal in self.grip_ends else self.finger(goal)
        # 브리지가 연결되기 전에 보낸 명령은 사라지니까 연결될 때까지 기다림.
        while not self.grip_pub.get_subscription_count():
            rclpy.spin_once(self, timeout_sec=0.05)
        start = self.now
        while self.now - start < 0.5 or self.grip_speed > 0.002:
            if self.now - start > 10:
                raise TimeoutError('집게가 멈추지 않음')
            self.grip_pub.publish(Float64(data=goal))
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.own:
            return max(0.0, sum(self.grip_at))
        # omy는 손가락이 회전하면서 닫혀서 각도로 폭을 계산함. grip_at의 0번은 오른쪽, 2번은 왼쪽 첫 마디.
        root, length, bent = self.finger_size()
        return max(0.0, sum(root + length * math.cos(self.grip_at[i] + bent) for i in (0, 2)))

    def finger(self, width):
        """벌릴 폭(m)을 손가락 관절값으로 바꿈."""
        if self.own:
            return width / 2
        root, length, bent = self.finger_size()
        return math.acos((width / 2 - root) / length) - bent

    def finger_size(self):
        """손가락 치수를 돌려줌(omy용). 첫 관절까지 거리에서 PAD를 뺀 값, 첫 마디 길이, 열렸을 때 각도 순서."""
        first, second = self.origins['arm_rh_r1_joint'], self.origins['arm_rh_r2']
        return first[1] - PAD, math.hypot(*second[1:]), math.atan2(second[2], second[1])


def main():
    if len(sys.argv) not in (4, 5):
        sys.exit('사용법: ros2 run robot_mission arm_goto X Y Z [집게 기울기]')
    *target, tilt = [float(v) for v in sys.argv[1:]] + [None] * (5 - len(sys.argv))
    rclpy.init()
    node = ArmGoto()
    tilt, goal = node.plan(target, tilt)
    print('집게 기울기(도): ', tilt)
    print('관절 목표(도): ', [round(math.degrees(a), 2) for a in goal])
    node.move(goal)
    end = time.monotonic() + HOLD
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    reached = node.tip(node.angles, *node.size)
    print('도착 위치(m): ', [round(v, 4) for v in reached],
          f'오차 {1000 * math.dist(reached, target):.2f}mm')
    node.move(node.home)
    print('원위치로 돌아옴')
    rclpy.shutdown()

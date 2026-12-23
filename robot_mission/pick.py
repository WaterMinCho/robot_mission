"""1m 앞으로 가서 왼쪽 받침대의 상자를 집어 들었다가 제자리에 다시 내려놓음."""
# 실행: ros2 run robot_mission pick (로봇이 출발 위치에 있어야 함)
import math
import sys

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.signals import SignalHandlerOptions
from robot_mission.arm_goto import ArmGoto

# 상자 위치는 worlds/warehouse.sdf 값을 출발 위치(spawn_y -0.9) 기준으로 바꿔서 적음.
# 카메라로 찾는 기능은 아직 없음.
BOX = (0.82, 0.54, 0.375)  # 집을 위치(m). z는 base_link 기준이고 상자 가운데보다 5cm 위
BOX_WIDTH = 0.07  # 상자 폭(m)
DRIVE = 1.0       # 앞으로 가는 거리(m). 여기서 멈추면 상자가 팔 바로 왼쪽에 있음
SPEED = 0.2       # 주행 속도(m/s)
BACK = (0.12, 0.10, 0.08, 0.06, 0.04, 0.02, 0.0)  # 집을 위치까지 남은 거리(m). 12cm 앞에서 2cm씩 들어감
LIFT = (0.0, 0.02, 0.04, 0.06, 0.08, 0.10)  # 들어 올리는 높이(m). 2cm씩 곧게 올리고 내려놓을 때는 거꾸로 감
SQUEEZE = 0.01    # 상자를 꽉 잡으려고 상자 폭보다 더 닫는 거리(m)
EMPTY = BOX_WIDTH - SQUEEZE / 2  # 집게가 벌어진 폭(m)이 이보다 작으면 상자를 못 잡은 것
# 직접 만든 집게를 상자 쪽으로 더 밀어 넣는 거리(m). 손가락 길이 0.10 - 상자 깊이의 절반 0.025 - 여유 0.002.
# 손가락 끝으로만 잡으면 팔이 움직일 때 상자가 집게 안에서 돌아감.
DEEP = 0.073


class Pick(ArmGoto):
    """ArmGoto에 주행과 상자 집기를 추가한 노드."""

    def __init__(self):
        super().__init__()
        self.pose = None
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        while self.pose is None:
            rclpy.spin_once(self, timeout_sec=0.1)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.speed = msg.twist.twist.linear.x

    def drive(self, distance):
        """/odom의 x가 distance(m)가 될 때까지 앞으로 감. 이미 지났으면 안 움직임."""
        twist = Twist()
        twist.linear.x = SPEED
        try:
            while self.pose[0] < distance:
                self.cmd.publish(twist)
                rclpy.spin_once(self, timeout_sec=0.1)
        finally:
            self.cmd.publish(Twist())  # Ctrl+C로 끊어도 차는 세움
        while abs(self.speed) > 0.001:
            self.cmd.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.pose[0]

    def reach(self, back=0.0, up=0.0):
        """집을 위치에서 로봇 쪽으로 back, 위로 up만큼 떨어진 곳에 갈 관절 각도를 계산함."""
        x, y, yaw = self.pose
        dx, dy = BOX[0] - x, BOX[1] - y
        back -= DEEP if self.own else 0
        target = (dx * math.cos(yaw) + dy * math.sin(yaw),
                  dy * math.cos(yaw) - dx * math.sin(yaw) - back, BOX[2] + up)
        return self.plan(target, tilt=0)[1]

    def follow(self, goals):
        for goal in goals:
            self.move(goal)

    def check(self, lost):
        """집게를 한 번 더 닫아보고, 상자가 없으면 lost를 출력하고 끝냄."""
        if self.grip(BOX_WIDTH - SQUEEZE) < EMPTY:
            sys.exit(lost)

    def release(self, way):
        """집게를 열고, 들어갔던 길로 다시 나와서 원위치로 감."""
        self.grip('open')
        self.follow([*way[::-1], self.home])


def main():
    # 그냥 init()만 하면 Ctrl+C를 눌렀을 때 통신이 먼저 끊겨서 정지 명령이 안 나감.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Pick()
    print(f'출발 위치에서 간 거리: {node.drive(DRIVE):.3f}m')
    # 팔을 움직이기 전에 자세를 전부 계산해 둠. 하나라도 안 닿으면 여기서 끝남.
    way = [node.reach(back) for back in BACK]
    lift = [node.reach(up=up) for up in LIFT]
    node.grip('open')
    node.follow(way)
    width = node.grip(BOX_WIDTH - SQUEEZE)
    print(f'집은 폭: {1000 * width:.1f}mm')
    if width < EMPTY:
        node.release(way)
        sys.exit('상자를 놓침')
    node.follow([*lift, node.home])
    node.check('돌아오는 길에 상자를 떨어뜨림')
    print('상자를 들고 원위치로 돌아옴')
    node.move(lift[-1])
    node.check('내려놓으러 가다가 상자를 떨어뜨림')
    node.follow(lift[::-1])
    node.release(way)
    print('상자를 제자리에 내려놓음')
    rclpy.shutdown()

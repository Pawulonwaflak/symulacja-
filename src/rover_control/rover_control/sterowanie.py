import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState


# Kolejność kół: rl, rr, ml, mr, fl, fr. FLIP i STEER_SIGN kompensują odbite osie jointów w URDF.
FLIP = [-1, 1, -1, 1, -1, 1]
STEER_SIGN = -1


class Sterowanie(Node):
    def __init__(self):
        super().__init__('sterowanie')

        self.a = self.declare_parameter('a', 0.198).value
        self.b = self.declare_parameter('b', 0.124).value
        self.wheel_radius = self.declare_parameter('wheel_radius', 0.063).value
        self.rate = self.declare_parameter('rate', 50.0).value
        self.max_steer = math.radians(self.declare_parameter('steer_limit_deg', 90.0).value)

        a = self.a
        b = self.b
        self.wheel_positions = [
            (-a, b),
            (-a, -b),
            (0.0, b),
            (0.0, -b),
            (a, b),
            (a, -b),
        ]
        self.steer_joints = [
            'rl_steer_joint',
            'rr_steer_joint',
            'ml_steer_joint',
            'mr_steer_joint',
            'fl_steer_joint',
            'fr_steer_joint',
        ]

        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0

        self.angles = [0.0] * 6
        self.speeds = [0.0] * 6
        self.steer_pos = [0.0] * 6

        self.steer_pub = self.create_publisher(
            Float64MultiArray, '/steer_position_controller/commands', 10)
        self.wheel_pub = self.create_publisher(
            Float64MultiArray, '/wheel_velocity_controller/commands', 10)

        self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)

        self.create_timer(1.0 / self.rate, self.tick)

    def cmd_callback(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.omega = msg.angular.z

    def joint_state_callback(self, msg: JointState):
        positions = {}
        for name, position in zip(msg.name, msg.position):
            positions[name] = position

        self.steer_pos = []
        for joint in self.steer_joints:
            self.steer_pos.append(positions.get(joint, 0.0))

    def solve(self):
        robot_stopped = math.hypot(self.vx, self.vy) < 1e-4 and abs(self.omega) < 1e-4
        if robot_stopped:
            return list(self.angles), [0.0] * 6

        angles = []
        speeds = []

        for i in range(6):
            x, y = self.wheel_positions[i]

            wheel_vx = self.vx - self.omega * y
            wheel_vy = self.vy + self.omega * x

            angle = math.atan2(wheel_vy, wheel_vx)
            speed = math.hypot(wheel_vx, wheel_vy)

            prev_angle = self.angles[i] * STEER_SIGN

            diff = math.atan2(math.sin(angle - prev_angle), math.cos(angle - prev_angle))

            # Zamiast skręcać o ponad 90 st., skręcamy mniej i kręcimy kołem do tyłu
            if diff > math.pi / 2:
                angle = prev_angle + diff - math.pi
                speed = -speed
            elif diff < -math.pi / 2:
                angle = prev_angle + diff + math.pi
                speed = -speed
            else:
                angle = prev_angle + diff

            if angle > self.max_steer:
                angle = angle - math.pi
                speed = -speed
            elif angle < -self.max_steer:
                angle = angle + math.pi
                speed = -speed

            wheel_omega = speed / self.wheel_radius * FLIP[i]

            angles.append(angle * STEER_SIGN)
            speeds.append(wheel_omega)

        return angles, speeds

    def tick(self):
        self.angles, self.speeds = self.solve()
        self.steer_pub.publish(Float64MultiArray(data=self.angles))

        for i in range(6):
            error = self.angles[i] - self.steer_pos[i]
            scale = max(0.0, math.cos(error))
            self.speeds[i] = self.speeds[i] * scale

        self.wheel_pub.publish(Float64MultiArray(data=self.speeds))

    def stop(self):
        self.wheel_pub.publish(Float64MultiArray(data=[0.0] * 6))
        self.steer_pub.publish(Float64MultiArray(data=[0.0] * 6))


def main(args=None):
    rclpy.init(args=args)
    node = Sterowanie()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Zatrzymywanie robota...')
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

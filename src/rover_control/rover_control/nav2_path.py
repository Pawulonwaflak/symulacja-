import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class Nav2PathRelay(Node):
    def __init__(self):
        super().__init__('nav2_path_relay')

        self.start_pose = None
        self.path_msg = None

        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.create_subscription(Odometry, '/odom_ground_truth', self.odom_cb, 10)

        self.path_pub = self.create_publisher(Path, '/path', 10)
        self.create_timer(1.0, self.publish_path)

        self.get_logger().info('Pośrednik Nav2 gotowy. Czekam na /goal_pose...')

    def odom_cb(self, msg: Odometry):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose = msg.pose.pose
        self.start_pose = pose

    def goal_cb(self, msg: PoseStamped):
        if self.start_pose is None:
            self.get_logger().warn('Brak odometrii! Czekam na /odom_ground_truth.')
            return

        if not self.planner.server_is_ready():
            self.get_logger().warn('planner_server z Nav2 nie jest gotowy.')
            return

        goal = ComputePathToPose.Goal()
        goal.goal = msg
        goal.start = self.start_pose
        goal.use_start = True
        goal.planner_id = 'GridBased'

        future = self.planner.send_goal_async(goal)
        future.add_done_callback(self.goal_response_cb)

    def goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 odrzucił cel.')
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_cb)

    def result_cb(self, future):
        nav2_path = future.result().result.path
        if len(nav2_path.poses) == 0:
            self.get_logger().warn('Nav2 nie znalazł ścieżki do celu!')
            return

        points = []
        for pose_stamped in nav2_path.poses:
            x = pose_stamped.pose.position.x
            y = pose_stamped.pose.position.y
            points.append((x, y))

        # Co drugi punkt, jak w traj.py. Ostatni podmieniamy na cel zamiast doklejać,
        # żeby końcowy odcinek nie był bardzo krótki (dziwny kierunek)
        sampled_points = points[::2]
        sampled_points[-1] = points[-1]

        self.path_msg = self.build_path_msg(sampled_points)
        self.publish_path()

        self.get_logger().info(f'Nowa ścieżka z Nav2! Punkty: {len(self.path_msg.poses)}')

    def build_path_msg(self, points):
        path = Path()
        path.header.frame_id = 'map'

        yaw = 0.0
        for i in range(len(points)):
            x, y = points[i]

            is_last = (i == len(points) - 1)
            if not is_last:
                next_x, next_y = points[i + 1]
                yaw = math.atan2(next_y - y, next_x - x)

            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)

            path.poses.append(pose)

        return path

    def publish_path(self):
        if self.path_msg is None:
            return

        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Nav2PathRelay()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

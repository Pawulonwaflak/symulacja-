import math

import numpy as np
import casadi as ca
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path


# Najbliższego punktu ścieżki szukamy najwyżej tyle punktów do przodu
SEARCH_AHEAD = 25

# Robot jest "przy końcu ścieżki", gdy zostało mniej punktów niż tyle
PATH_END_POINTS = 5


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def angle_difference(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class MPCSterownik(Node):
    def __init__(self):
        super().__init__('mpc_sterownik')

        self.rate = self.declare_parameter('rate', 10.0).value
        self.dt = 1.0 / self.rate
        self.N = self.declare_parameter('N', 30).value

        self.v_max = self.declare_parameter('v_max', 0.1).value
        self.v_min = self.declare_parameter('v_min', -0.1).value
        self.omega_max = self.declare_parameter('omega_max', 0.4).value

        self.w_x = self.declare_parameter('w_x', 20.0).value
        self.w_y = self.declare_parameter('w_y', 20.0).value
        self.w_theta = self.declare_parameter('w_theta', 10.0).value
        self.w_v = self.declare_parameter('w_v', 0.1).value
        self.w_omega = self.declare_parameter('w_omega', 1.0).value
        self.w_dv = self.declare_parameter('w_dv', 1.5).value
        self.w_domega = self.declare_parameter('w_domega', 8.0).value

        self.global_frame = self.declare_parameter('global_frame', 'map').value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value
        self.pose_timeout = self.declare_parameter('pose_timeout', 0.3).value
        # Martwa strefa przy celu [m]: w niej robot staje na stałe. 0.0 = wyłączona
        self.goal_tolerance = self.declare_parameter('goal_tolerance', 0.10).value

        self.current_state = np.zeros(3)
        self.prev_u = np.zeros(2)
        self.path_points = []
        self.last_closest_idx = 0
        self.warm_start_ready = False
        self.goal_reached = False

        self.setup_mpc()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Path, '/path', self.path_callback, 10)

        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'Węzeł MPC uruchomiony (rate={self.rate}Hz, N={self.N})')

    def setup_mpc(self):
        self.opti = ca.Opti()

        self.X = self.opti.variable(3, self.N + 1)
        self.U = self.opti.variable(2, self.N)

        self.P_x0 = self.opti.parameter(3)
        self.P_u_prev = self.opti.parameter(2)
        self.P_ref = self.opti.parameter(3, self.N)
        self.P_w_theta = self.opti.parameter()

        self.opti.subject_to(self.X[:, 0] == self.P_x0)

        cost = 0
        for k in range(self.N):
            x_k = self.X[0, k]
            y_k = self.X[1, k]
            theta_k = self.X[2, k]

            v_k = self.U[0, k]
            omega_k = self.U[1, k]

            x_ref = self.P_ref[0, k]
            y_ref = self.P_ref[1, k]
            theta_ref = self.P_ref[2, k]

            x_next = x_k + v_k * ca.cos(theta_k) * self.dt
            y_next = y_k + v_k * ca.sin(theta_k) * self.dt
            theta_next = theta_k + omega_k * self.dt

            self.opti.subject_to(self.X[0, k + 1] == x_next)
            self.opti.subject_to(self.X[1, k + 1] == y_next)
            self.opti.subject_to(self.X[2, k + 1] == theta_next)

            cost += self.w_x * (x_k - x_ref) ** 2
            cost += self.w_y * (y_k - y_ref) ** 2
            cost += self.P_w_theta * (1.0 - ca.cos(theta_k - theta_ref))

            cost += self.w_v * v_k ** 2
            cost += self.w_omega * omega_k ** 2

            if k == 0:
                v_before = self.P_u_prev[0]
                omega_before = self.P_u_prev[1]
            else:
                v_before = self.U[0, k - 1]
                omega_before = self.U[1, k - 1]

            dv = v_k - v_before
            domega = omega_k - omega_before
            cost += self.w_dv * dv ** 2
            cost += self.w_domega * domega ** 2

        x_end = self.X[0, self.N]
        y_end = self.X[1, self.N]
        theta_end = self.X[2, self.N]

        x_ref_end = self.P_ref[0, self.N - 1]
        y_ref_end = self.P_ref[1, self.N - 1]
        theta_ref_end = self.P_ref[2, self.N - 1]

        cost += 2.0 * self.w_x * (x_end - x_ref_end) ** 2
        cost += 2.0 * self.w_y * (y_end - y_ref_end) ** 2
        cost += 2.0 * self.P_w_theta * (1.0 - ca.cos(theta_end - theta_ref_end))

        self.opti.minimize(cost)

        self.opti.subject_to(self.opti.bounded(self.v_min, self.U[0, :], self.v_max))
        self.opti.subject_to(self.opti.bounded(-self.omega_max, self.U[1, :], self.omega_max))

        solver_options = {
            'ipopt.print_level': 0,
            'print_time': 0,
            'ipopt.max_iter': 100,
            'ipopt.acceptable_tol': 1e-4,
            'ipopt.warm_start_init_point': 'yes',
        }
        self.opti.solver('ipopt', solver_options)

    def update_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_frame, Time())
        except TransformException as e:
            self.get_logger().warn(
                f'Brak TF {self.global_frame} -> {self.robot_frame}: {e}',
                throttle_duration_sec=2.0)
            return False

        tf_time = Time.from_msg(tf.header.stamp)
        age = (self.get_clock().now() - tf_time).nanoseconds * 1e-9
        if age > self.pose_timeout:
            self.get_logger().warn(
                f'TF {self.global_frame} -> {self.robot_frame} za stary: {age:.2f} s',
                throttle_duration_sec=2.0)
            return False

        x = tf.transform.translation.x
        y = tf.transform.translation.y
        raw_theta = yaw_from_quaternion(tf.transform.rotation)

        # Kąt "ciągły": bez skoku o 2*pi przy przejściu przez +-pi
        prev_theta = self.current_state[2]
        theta = prev_theta + angle_difference(raw_theta, prev_theta)

        self.current_state = np.array([x, y, theta])
        return True

    def path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            return

        raw_points = []
        for pose_stamped in msg.poses:
            x = pose_stamped.pose.position.x
            y = pose_stamped.pose.position.y
            theta = yaw_from_quaternion(pose_stamped.pose.orientation)
            raw_points.append((x, y, theta))

        points = []
        for i in range(len(raw_points)):
            point = raw_points[i]

            is_last = (i == len(raw_points) - 1)
            if not is_last:
                next_point = raw_points[i + 1]
                distance = math.hypot(next_point[0] - point[0], next_point[1] - point[1])
                if distance < 1e-4:
                    continue

            points.append(point)

        # Planer co 1 s publikuje tę samą ścieżkę, postęp zerujemy tylko przy nowej
        if points != self.path_points:
            self.last_closest_idx = 0
            self.goal_reached = False

        self.path_points = points

    def find_closest_point_index(self):
        robot_x = self.current_state[0]
        robot_y = self.current_state[1]

        # Szukamy tylko do przodu, żeby na zakręcie nie wrócić na wcześniejszy fragment ścieżki
        search_start = self.last_closest_idx
        search_end = min(self.last_closest_idx + SEARCH_AHEAD, len(self.path_points))

        closest_idx = search_start
        closest_dist = float('inf')
        for i in range(search_start, search_end):
            px, py, _ = self.path_points[i]
            dist = (px - robot_x) ** 2 + (py - robot_y) ** 2
            if dist < closest_dist:
                closest_dist = dist
                closest_idx = i

        return closest_idx

    def get_reference_window(self):
        closest_idx = self.find_closest_point_index()
        self.last_closest_idx = closest_idx

        last_idx = len(self.path_points) - 1

        ref_window = np.zeros((3, self.N))
        for k in range(self.N):
            idx = min(closest_idx + k + 1, last_idx)
            x, y, theta = self.path_points[idx]
            ref_window[0, k] = x
            ref_window[1, k] = y
            ref_window[2, k] = theta

        return ref_window

    def tick(self):
        if not self.update_pose():
            self.stop()
            return

        if not self.path_points:
            return

        goal_x, goal_y, _ = self.path_points[-1]
        dist_to_goal = math.hypot(goal_x - self.current_state[0], goal_y - self.current_state[1])
        near_path_end = self.last_closest_idx >= len(self.path_points) - PATH_END_POINTS

        if dist_to_goal < self.goal_tolerance and near_path_end:
            self.goal_reached = True

        if self.goal_reached:
            self.stop()
            return

        ref_window = self.get_reference_window()

        # Waga orientacji maleje do 0, gdy okno MPC dochodzi do końca ścieżki
        points_left = len(self.path_points) - 1 - self.last_closest_idx
        theta_scale = min(1.0, points_left / self.N)

        self.opti.set_value(self.P_x0, self.current_state)
        self.opti.set_value(self.P_u_prev, self.prev_u)
        self.opti.set_value(self.P_ref, ref_window)
        self.opti.set_value(self.P_w_theta, self.w_theta * theta_scale)

        if not self.warm_start_ready:
            initial_X = np.zeros((3, self.N + 1))
            for k in range(self.N + 1):
                initial_X[:, k] = self.current_state
            self.opti.set_initial(self.X, initial_X)
            self.opti.set_initial(self.U, np.zeros((2, self.N)))

        try:
            sol = self.opti.solve()
            x_sol = sol.value(self.X)
            u_sol = sol.value(self.U)

            v_cmd = float(u_sol[0, 0])
            omega_cmd = float(u_sol[1, 0])

            self.set_warm_start(x_sol, u_sol)

        except RuntimeError:
            self.get_logger().warn('Solver MPC nie znalazł optimum! Zatrzymuję awaryjnie.')
            v_cmd = 0.0
            omega_cmd = 0.0
            self.warm_start_ready = False

        self.publish_cmd(v_cmd, omega_cmd)
        self.prev_u = np.array([v_cmd, omega_cmd])

    def set_warm_start(self, x_sol, u_sol):
        x_shifted = np.hstack((x_sol[:, 1:], x_sol[:, -1:]))
        u_shifted = np.hstack((u_sol[:, 1:], u_sol[:, -1:]))

        self.opti.set_initial(self.X, x_shifted)
        self.opti.set_initial(self.U, u_shifted)
        self.warm_start_ready = True

    def stop(self):
        self.publish_cmd(0.0, 0.0)
        self.prev_u = np.zeros(2)

    def publish_cmd(self, v, omega):
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = omega
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MPCSterownik()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Zatrzymywanie MPC...')
        node.publish_cmd(0.0, 0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

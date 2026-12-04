import math
import heapq

import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path, Odometry
from geometry_msgs.msg import PoseStamped


OCCUPIED_THRESHOLD = 50

SAFETY_MARGIN_CELLS = 1

MOVES = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, 1.41),
    (-1, 1, 1.41),
    (1, -1, 1.41),
    (-1, -1, 1.41),
]


class SimpleAStarPlanner(Node):
    def __init__(self):
        super().__init__('simple_astar_planner')

        self.grid = None
        self.map_info = None
        self.path_msg = None
        self.start_pos = (0.0, 0.0)

        self.create_subscription(OccupancyGrid, '/map', self.map_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.create_subscription(Odometry, '/odom_ground_truth', self.odom_cb, 10)

        self.path_pub = self.create_publisher(Path, '/path', 10)

        self.create_timer(1.0, self.publish_path)

        self.get_logger().info('Planer A* gotowy. Czekam na /map oraz /goal_pose...')

    def odom_cb(self, msg: Odometry):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.start_pos = (x, y)

    def map_cb(self, msg: OccupancyGrid):
        if self.grid is None:
            self.get_logger().info('Mapa odebrana pomyślnie!')

        self.map_info = msg.info

        flat = np.array(msg.data, dtype=np.int8)
        self.grid = flat.reshape((msg.info.height, msg.info.width))

    def goal_cb(self, msg: PoseStamped):
        if self.grid is None:
            self.get_logger().warn('Brak mapy! Czekam na /map.')
            return

        start_x, start_y = self.start_pos
        start_cell = self.world_to_grid(start_x, start_y)
        goal_cell = self.world_to_grid(msg.pose.position.x, msg.pose.position.y)

        path_cells = self.astar(start_cell, goal_cell)
        if not path_cells:
            return

        sampled_cells = path_cells[::2]
        last_cell = path_cells[-1]
        if sampled_cells[-1] != last_cell:
            sampled_cells.append(last_cell)

        points = []
        for ix, iy in sampled_cells:
            points.append(self.grid_to_world(ix, iy))

        self.path_msg = self.build_path_msg(points)
        self.publish_path()

        self.get_logger().info(
            f'Nowa ścieżka z {start_x:.2f}, {start_y:.2f}! '
            f'Punkty: {len(self.path_msg.poses)}')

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

    def is_inside_map(self, ix, iy):
        height, width = self.grid.shape
        r = SAFETY_MARGIN_CELLS

        inside_x = r <= ix < width - r
        inside_y = r <= iy < height - r
        return inside_x and inside_y

    def is_near_obstacle(self, ix, iy):
        r = SAFETY_MARGIN_CELLS
        area = self.grid[iy - r:iy + r + 1, ix - r:ix + r + 1]
        return (area > OCCUPIED_THRESHOLD).any()

    def astar(self, start, goal):
        goal_x, goal_y = goal

        if not self.is_inside_map(goal_x, goal_y):
            self.get_logger().error('Cel poza mapą lub zbyt blisko granicy!')
            return None

        if self.is_near_obstacle(goal_x, goal_y):
            self.get_logger().error('Cel leży w przeszkodzie lub zbyt blisko ściany!')
            return None

        open_list = [(0.0, start)]
        came_from = {}
        g_score = {start: 0.0}
        closed_set = set()

        while open_list:
            _, current = heapq.heappop(open_list)

            if current == goal:
                return self.reconstruct_path(came_from, current)

            if current in closed_set:
                continue
            closed_set.add(current)

            for dx, dy, move_cost in MOVES:
                nx = current[0] + dx
                ny = current[1] + dy
                neighbor = (nx, ny)

                if not self.is_inside_map(nx, ny):
                    continue
                if neighbor in closed_set:
                    continue
                if self.is_near_obstacle(nx, ny):
                    continue

                new_g = g_score[current] + move_cost
                old_g = g_score.get(neighbor, float('inf'))

                if new_g < old_g:
                    came_from[neighbor] = current
                    g_score[neighbor] = new_g

                    h = math.hypot(goal_x - nx, goal_y - ny)
                    f = new_g + h
                    heapq.heappush(open_list, (f, neighbor))

        self.get_logger().warn('Nie znaleziono przejezdnej ścieżki do celu!')
        return None

    def reconstruct_path(self, came_from, current):
        path = []
        while current in came_from:
            path.append(current)
            current = came_from[current]

        path.reverse()
        return path

    def world_to_grid(self, x, y):
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        resolution = self.map_info.resolution

        ix = int((x - origin_x) / resolution)
        iy = int((y - origin_y) / resolution)
        return ix, iy

    def grid_to_world(self, ix, iy):
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        resolution = self.map_info.resolution

        x = origin_x + (ix + 0.5) * resolution
        y = origin_y + (iy + 0.5) * resolution
        return x, y

    def publish_path(self):
        if self.path_msg is None:
            return

        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimpleAStarPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

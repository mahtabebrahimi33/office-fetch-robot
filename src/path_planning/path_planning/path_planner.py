
import numpy as np
import heapq
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner')
        self.grid = None
        self.width = 0
        self.height = 0
        self.resolution = 0.05
        self.origin_x = -5.0
        self.origin_y = -5.0

        self.robot_radius = 0.40
        self.inflation_cells = int(self.robot_radius / self.resolution)

        self.goal_world = None  

        self.map_sub = self.create_subscription(
            OccupancyGrid, '/my_map', self.map_callback, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/P1_robot0/goal_pose', self.goal_callback, 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)

       
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info('path planner started. Set a goal in RViz (2D Goal Pose).')

    def map_callback(self, msg):
        self.width = msg.info.width
        self.height = msg.info.height
        self.resolution = msg.info.resolution
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        self.grid = np.array(msg.data, dtype=np.int8).reshape(
            (self.height, self.width))

    def goal_callback(self, msg):
        self.goal_world = (msg.pose.position.x, msg.pose.position.y)
        self.get_logger().info(
            f'new goal: ({self.goal_world[0]:.2f}, {self.goal_world[1]:.2f})')
        self.plan()

    def get_robot_position(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'world', 'P1_robot0/base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            self.get_logger().warn('cannot get robot position (TF)')
            return None
        return (t.transform.translation.x, t.transform.translation.y)

    def world_to_grid(self, wx, wy):
        col = int((wx - self.origin_x) / self.resolution)
        row = int((wy - self.origin_y) / self.resolution)
        return row, col

    def grid_to_world(self, row, col):
        wx = col * self.resolution + self.origin_x
        wy = row * self.resolution + self.origin_y
        return wx, wy

    def build_obstacle_grid(self):
        blocked = (self.grid != 0)
        inflated = blocked.copy()
        r = self.inflation_cells
        occ_rows, occ_cols = np.where(blocked)
        for dr in range(-r, r + 1):
            for dc in range(-r, r + 1):
                if dr * dr + dc * dc > r * r:
                    continue
                rr = occ_rows + dr
                cc = occ_cols + dc
                valid = (rr >= 0) & (rr < self.height) & (cc >= 0) & (cc < self.width)
                inflated[rr[valid], cc[valid]] = True
        return inflated

    def plan(self):
        if self.grid is None:
            self.get_logger().warn('no map yet')
            return
        if self.goal_world is None:
            return

        start_world = self.get_robot_position()
        if start_world is None:
            return

        obstacles = self.build_obstacle_grid()
        start = self.world_to_grid(*start_world)
        goal = self.world_to_grid(*self.goal_world)

        if not (0 <= start[0] < self.height and 0 <= start[1] < self.width):
            self.get_logger().warn('start outside map')
            return
        if not (0 <= goal[0] < self.height and 0 <= goal[1] < self.width):
            self.get_logger().warn('goal outside map')
            return
        if obstacles[start[0], start[1]]:
            self.get_logger().warn('start cell is blocked')
            return
        if obstacles[goal[0], goal[1]]:
            self.get_logger().warn('goal cell is blocked')
            return

        path = self.astar(obstacles, start, goal)
        if path is None:
            self.get_logger().warn('no path found')
            return

        self.publish_path(path)
        self.get_logger().info(f'path found: {len(path)} cells')

    def astar(self, obstacles, start, goal):
        neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1),
                     (-1, -1), (-1, 1), (1, -1), (1, 1)]

        def h(a, b):
            return np.hypot(a[0] - b[0], a[1] - b[1])

        open_set = []
        heapq.heappush(open_set, (0.0, start))
        came_from = {}
        g_score = {start: 0.0}

        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                return path

            for dr, dc in neighbors:
                nr, nc = current[0] + dr, current[1] + dc
                if nr < 0 or nr >= self.height or nc < 0 or nc >= self.width:
                    continue
                if obstacles[nr, nc]:
                    continue
                step = np.hypot(dr, dc)
                tentative = g_score[current] + step
                neighbor = (nr, nc)
                if neighbor not in g_score or tentative < g_score[neighbor]:
                    g_score[neighbor] = tentative
                    f = tentative + h(neighbor, goal)
                    came_from[neighbor] = current
                    heapq.heappush(open_set, (f, neighbor))
        return None

    def publish_path(self, path):
        msg = Path()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        for (row, col) in path:
            wx, wy = self.grid_to_world(row, col)
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.path_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PathPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

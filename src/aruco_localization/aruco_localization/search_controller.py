

import rclpy
import cv2
from collections import deque
from rclpy.node import Node
from std_msgs.msg import String, Bool
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
from tf2_ros import Buffer, TransformListener
from tf2_ros import (
    LookupException,
    ConnectivityException,
    ExtrapolationException
)
class SearchController(Node):
    def __init__(self):
        super().__init__('search_controller')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
        self.tf_buffer, self
        )
        self.reachability_timer = self.create_timer(
            2.0,
            self.test_reachability
        )
        self.map = None
        self.safe_grid = None

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/my_map',
            self.map_callback,
            10
        )

             
        self.waypoints = []
        self.route_ready = False

        self.current_waypoint = 0
        self.search_active = False
        self.target_found = False
        self.waiting_for_goal = False
        self.goal_pub = self.create_publisher(
            PoseStamped,
            '/P1_robot0/goal_pose',
            10
        )

        self.target_sub = self.create_subscription(
            String,
            '/search/target',
            self.target_callback,
            10
        )

        self.detection_sub = self.create_subscription(
            Bool,
            '/search/target_found',
            self.detection_callback,
            10
        )
        self.goal_reached_sub = self.create_subscription(
            Bool,
            '/navigation/goal_reached',
            self.goal_reached_callback,
            10
        )

        self.get_logger().info(
            'Search controller started, waiting for target.'
        )

    
    def send_waypoint(self, x, y):
        
        goal = PoseStamped()
        goal.header.frame_id = 'world'
        goal.header.stamp = self.get_clock().now().to_msg()

        
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)
        self.waiting_for_goal = True
        self.get_logger().info(
            f'Sent waypoint: x={x:.2f}, y={y:.2f}'
        )
    
    def map_callback(self, msg):
        self.map = msg

        self.map_width = msg.info.width
        self.map_height = msg.info.height
        self.map_resolution = msg.info.resolution

        self.map_origin_x = msg.info.origin.position.x
        self.map_origin_y = msg.info.origin.position.y
        self.grid = np.array(msg.data, dtype=np.int8).reshape(
            self.map_height, self.map_width
        )
        self.safe_grid = self.build_safe_grid()
        if not hasattr(self, 'waypoints_tested'):
            self.waypoints_tested = True

            candidates = self.generate_waypoints()

            self.get_logger().info(
                f'Automatic waypoint test: {len(candidates)} candidates'
            )

            self.get_logger().info(
                f'First 10 candidates: {candidates[:10]}'
            )
    
    def build_safe_grid(self):
        if self.map is None:
            return None

        
        blocked = (self.grid != 0).astype(np.uint8)

        
        radius = int(0.40 / self.map_resolution)

       
        offsets = np.arange(-radius, radius + 1)
        yy, xx = np.meshgrid(offsets, offsets)
        kernel = ((xx * xx + yy * yy) <= radius * radius).astype(
            np.uint8
        )

        
        inflated = cv2.dilate(blocked, kernel)
        safe = (inflated == 0)
        safe[:radius, :] = False
        safe[-radius:, :] = False
        safe[:, :radius] = False
        safe[:, -radius:] = False

        return safe

    
    def is_safe_cell(self, row, col):
        if self.safe_grid is None:
            return False

        if not (0 <= row < self.map_height and
                0 <= col < self.map_width):
            return False

        return bool(self.safe_grid[row, col])
    
    def get_robot_position(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                'world',
                'P1_robot0/base_link',
                rclpy.time.Time()
            )

        except (
            LookupException,
            ConnectivityException,
            ExtrapolationException
        ):
            self.get_logger().warn(
                'Cannot get robot position from TF'
            )
            return None

        x = transform.transform.translation.x
        y = transform.transform.translation.y

        return x, y
    
    def world_to_grid(self, x, y):
        col = int(
            (x - self.map_origin_x) / self.map_resolution
        )

        row = int(
            (y - self.map_origin_y) / self.map_resolution
        )

        return row, col
    
    def test_reachability(self):
        if self.safe_grid is None:
            self.get_logger().warn('Safety grid not ready')
            return

        position = self.get_robot_position()

        if position is None:
            return

        x, y = position
        row, col = self.world_to_grid(x, y)

        self.get_logger().info(
            f'Robot position: ({x:.2f}, {y:.2f})'
        )

        self.get_logger().info(
            f'Robot grid cell: row={row}, col={col}'
        )

        reachable = self.find_reachable_cells(row, col)

        self.get_logger().info(
            f'BFS found {len(reachable)} reachable cells'
        )
        
        candidates = self.generate_waypoints()

        reachable_waypoints = []

        for wx, wy in candidates:
            waypoint_row, waypoint_col = self.world_to_grid(
                wx, wy
            )

            if (waypoint_row, waypoint_col) in reachable:
                reachable_waypoints.append((wx, wy))

        self.get_logger().info(
            f'Reachable waypoints: {len(reachable_waypoints)} '
            f'out of {len(candidates)}'
        )

        self.get_logger().info(
            f'First 10 reachable waypoints: '
            f'{reachable_waypoints[:10]}'
        )
        ordered_waypoints = self.order_waypoints(reachable_waypoints)
        nearest_waypoints = self.order_by_nearest(
            reachable_waypoints, x, y
        )

        nearest_distances = []

        for i in range(len(nearest_waypoints) - 1):
            x1, y1 = nearest_waypoints[i]
            x2, y2 = nearest_waypoints[i + 1]

            nearest_distances.append(
                np.hypot(x2 - x1, y2 - y1)
            )

        if nearest_waypoints:
            first_x, first_y = nearest_waypoints[0]

            self.get_logger().info(
                f'Nearest-neighbor first waypoint: '
                f'({first_x:.2f}, {first_y:.2f})'
            )

        if nearest_distances:
            self.get_logger().info(
                f'Nearest-neighbor route distance: '
                f'{sum(nearest_distances):.2f} m'
            )

            self.get_logger().info(
                f'Nearest-neighbor longest jump: '
                f'{max(nearest_distances):.2f} m'
            )
        if ordered_waypoints:
            distances_to_robot = [
                np.hypot(wx - x, wy - y)
                for wx, wy in ordered_waypoints
            ]

            closest_index = int(np.argmin(distances_to_robot))

            closest_x, closest_y = ordered_waypoints[closest_index]

            self.get_logger().info(
                f'Closest waypoint: {closest_index + 1}, '
                f'x={closest_x:.2f}, y={closest_y:.2f}'
            )

            self.get_logger().info(
                f'Distance to closest waypoint: '
                f'{distances_to_robot[closest_index]:.2f} m'
            )
        ordered_waypoints = self.choose_start_direction(
            ordered_waypoints, x, y
        )
        if ordered_waypoints:
            self.waypoints = ordered_waypoints
            self.route_ready = True

            self.get_logger().info(
                f'Automatic search route ready: '
                f'{len(self.waypoints)} waypoints'
            )

        if ordered_waypoints:
            first_x, first_y = ordered_waypoints[0]

            self.get_logger().info(
                f'Selected first waypoint: ({first_x:.2f}, {first_y:.2f})'
            )

            self.get_logger().info(
                f'Distance from robot to first waypoint: '
                f'{np.hypot(first_x - x, first_y - y):.2f} m'
            )
        distances = []

        for i in range(len(ordered_waypoints) - 1):
            x1, y1 = ordered_waypoints[i]
            x2, y2 = ordered_waypoints[i + 1]

            distance = np.hypot(x2 - x1, y2 - y1)
            distances.append(distance)

        if distances:
            self.get_logger().info(
                f'Longest waypoint jump: {max(distances):.2f} m'
            )

            self.get_logger().info(
                f'Total straight-line route distance: '
                f'{sum(distances):.2f} m'
            )


        self.get_logger().info(
            f'Ordered waypoints: {len(ordered_waypoints)}'
        )

        for i, (wx, wy) in enumerate(ordered_waypoints):
            self.get_logger().info(
                f'Waypoint {i + 1}: x={wx:.2f}, y={wy:.2f}'
            )

        self.reachability_timer.cancel()


    def generate_waypoints(self):
        if self.map is None:
            self.get_logger().warn('Cannot generate waypoints: no map')
            return []

        waypoints = []

        # Check one candidate every 1 meter
        step = max(1, int(1.0 / self.map_resolution))

        for row in range(0, self.map_height, step):
            for col in range(0, self.map_width, step):

                if self.is_safe_cell(row, col):
                    x = self.map_origin_x + col * self.map_resolution
                    y = self.map_origin_y + row * self.map_resolution

                    waypoints.append((x, y))

        self.get_logger().info(
            f'Generated {len(waypoints)} candidate waypoints'
        )

        return waypoints
    
    def order_waypoints(self, waypoints):
        # Group waypoints by their sampled map row
        rows = {}

        for x, y in waypoints:
            row, col = self.world_to_grid(x, y)
            sampled_row = round(
                row / max(1, int(1.0 / self.map_resolution))
            )
            rows.setdefault(sampled_row, []).append((x, y))

        ordered = []

        for index, row_key in enumerate(sorted(rows)):
            row_points = sorted(
                rows[row_key],
                key=lambda point: point[0],
                reverse=(index % 2 == 1)
            )

            ordered.extend(row_points)

        return ordered
    
    def choose_start_direction(self, waypoints, robot_x, robot_y):
        if not waypoints:
            return []

        first_x, first_y = waypoints[0]
        last_x, last_y = waypoints[-1]

        distance_first = np.hypot(
            first_x - robot_x,
            first_y - robot_y
        )

        distance_last = np.hypot(
            last_x - robot_x,
            last_y - robot_y
        )

        if distance_last < distance_first:
            self.get_logger().info(
                'Starting search from the end of the zigzag route'
            )
            return list(reversed(waypoints))

        self.get_logger().info(
            'Starting search from the beginning of the zigzag route'
        )
        return waypoints
    
    def order_by_nearest(self, waypoints, robot_x, robot_y):
        remaining = list(waypoints)
        ordered = []

        current_x = robot_x
        current_y = robot_y

        while remaining:
            closest = min(
                remaining,
                key=lambda p: np.hypot(
                    p[0] - current_x,
                    p[1] - current_y
                )
            )

            ordered.append(closest)
            remaining.remove(closest)

            current_x, current_y = closest

        return ordered


    def find_reachable_cells(self, start_row, start_col):
        if not self.is_safe_cell(start_row, start_col):
            self.get_logger().warn(
                'Robot starting cell is not safe'
            )
            return set()

        visited = {(start_row, start_col)}
        queue = deque([(start_row, start_col)])

        neighbors = [
            (-1, 0), (1, 0),
            (0, -1), (0, 1)
        ]

        while queue:
            row, col = queue.popleft()

            for dr, dc in neighbors:
                nr = row + dr
                nc = col + dc

                if (nr, nc) in visited:
                    continue

                if not self.is_safe_cell(nr, nc):
                    continue

                visited.add((nr, nc))
                queue.append((nr, nc))

        return visited

    def target_callback(self, msg):
        if not self.route_ready:
            self.get_logger().warn(
                'Search route not ready yet. '
                'Wait for automatic waypoint generation.'
            )
            return
        self.current_waypoint = 0
        self.target_found = False
        self.search_active = True
        self.waiting_for_goal = False
        self.get_logger().info(
            f'Search requested for: {msg.data}'
        )

        self.get_logger().info(
            'Waiting for configured search waypoints.'
        )
        if self.waypoints:
            x, y = self.waypoints[self.current_waypoint]
            self.send_waypoint(x, y)
        else:
            self.get_logger().warn('No search waypoints configured!')
            self.search_active = False
    
    def goal_reached_callback(self, msg):
        
        if not self.search_active or self.target_found:
            return

        
        if not msg.data or not self.waiting_for_goal:
            return

        self.get_logger().info(
            f'Waypoint {self.current_waypoint + 1} reached!'
        )

        self.waiting_for_goal = False

        
        self.current_waypoint += 1

        
        if self.current_waypoint >= len(self.waypoints):
            self.search_active = False
            self.get_logger().info(
                'All waypoints visited. Target not found.'
            )
            return

        
        x, y = self.waypoints[self.current_waypoint]
        self.send_waypoint(x, y)

  
    def detection_callback(self, msg):
        if not self.search_active or self.target_found:
            return

        if msg.data:
            self.target_found = True
            self.search_active = False

            self.get_logger().info(
                'Target detected. Search completed!'
            )


def main(args=None):
    rclpy.init(args=args)

    node = SearchController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

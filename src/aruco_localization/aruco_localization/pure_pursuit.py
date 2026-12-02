from std_msgs.msg import Bool,String
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import TwistStamped
from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')
        self.lookahead = 0.8
        self.max_speed = 0.3
        self.max_turn = 1.0
        self.goal_tolerance = 0.2
        self.path = []
        self.object_found = False
        self.detection_count = 0
        self.required_detections = 3

        self.detection_sub = self.create_subscription(
            Bool,
            '/object_detection/detected',
            self.detection_callback,
            10
        )
        self.target_sub = self.create_subscription(
            String,
            '/search/target',
            self.target_callback,
            10
        )
        self.path_sub = self.create_subscription(
            Path, '/planned_path', self.path_callback, 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/P1_robot0/cmd_vel', 10)
        
        self.goal_reached_pub = self.create_publisher(
            Bool,
            '/navigation/goal_reached',
            10
        )
        self.target_found_pub = self.create_publisher(
            Bool,
            '/search/target_found',
            10
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info('pure pursuit started, waiting for a path...')
    def target_callback(self, msg):
        self.object_found = False
        self.detection_count = 0
        self.path = []

    
        self.stop()

        self.get_logger().info(
            f'New search target: {msg.data}'
        )
    def detection_callback(self, msg):
        if self.object_found:
            return

        if msg.data:
            self.detection_count += 1
        else:
            self.detection_count = 0

        if self.detection_count >= self.required_detections:
            self.object_found = True
            self.path = []
            self.stop()
            found_msg = Bool()
            found_msg.data = True
            self.target_found_pub.publish(found_msg)

            self.get_logger().info(
                'Target confirmed in 3 frames! Robot stopped.'
            )
    
    def path_callback(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.get_logger().info(f'got path with {len(self.path)} points')

    def get_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'world', 'P1_robot0/base_link', rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None
        x = t.transform.translation.x
        y = t.transform.translation.y
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w
        yaw = 2.0 * np.arctan2(qz, qw)
        return x, y, yaw

    def control_loop(self):
        if self.object_found:
            self.stop()
            return
        if not self.path:
            return
 
        pose = self.get_robot_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        gx, gy = self.path[-1]
        dist_to_goal = np.hypot(gx - rx, gy - ry)
        if dist_to_goal < self.goal_tolerance:
            self.stop()
            self.path = []
            reached_msg = Bool()
            reached_msg.data = True
            self.goal_reached_pub.publish(reached_msg) 
            self.get_logger().info('goal reached')
            
            return

        # find the closest point on the path to the robot
        dists = [np.hypot(px - rx, py - ry) for (px, py) in self.path]
        closest_idx = int(np.argmin(dists))

        # look ahead ONLY among points after the closest one
        target = None
        for i in range(closest_idx, len(self.path)):
            px, py = self.path[i]
            if np.hypot(px - rx, py - ry) >= self.lookahead:
                target = (px, py)
                break
        if target is None:
            target = self.path[-1]

        tx, ty = target
        angle_to_target = np.arctan2(ty - ry, tx - rx)
        heading_error = np.arctan2(
            np.sin(angle_to_target - ryaw),
            np.cos(angle_to_target - ryaw))

        turn = np.clip(1.0 * heading_error, -self.max_turn, self.max_turn)
        if abs(heading_error) > 1.0:
            speed = 0.05
        else:
            speed = self.max_speed
        self.publish_cmd(speed, turn)

    def publish_cmd(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.publish_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

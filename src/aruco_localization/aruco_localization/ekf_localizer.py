import rclpy
from rclpy.node import Node
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import csv
from pathlib import Path



class EKFLocalizer(Node):
    def __init__(self):
        super().__init__('ekf_localizer')

        output_dir = Path.home() / '.ros' / 'office_fetch_robot'
        self.declare_parameter(
            'ekf_csv_path',
            str(output_dir / 'ekf_estimated_trajectory.csv'),
        )
        self.ekf_csv_path = Path(
            self.get_parameter('ekf_csv_path').value
        ).expanduser()
        self.ekf_csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.state = np.array([0.0, 0.0, 0.0])

        self.covariance = np.diag([1.0, 1.0, 1.0])

        self.last_time = None
        self.last_stamp = None

        self.odom_sub = self.create_subscription(

            Odometry,
            '/P1_robot0/wheel_odom',
            self.odom_callback,
            10,
        )
        
        self.aruco_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/aruco_pose',
            self.aruco_callback,
            10,

        )

        self.tf_broadcaster = TransformBroadcaster(self)

        with open(self.ekf_csv_path, mode='w', newline='') as f:
            csv.writer(f).writerow(['time_sec', 'estimated_x', 'estimated_y', 'estimated_z'])











        self.get_logger().info('EKF node started!')
    def odom_callback(self, msg):
        v = msg.twist.twist.linear.x
        w = msg.twist.twist.angular.z

        stamp = msg.header.stamp
        self.last_stamp = msg.header.stamp

        now = stamp.sec +stamp.nanosec / 1e9

        if self.last_time is None:
            self.last_time = now
            return
        


        dt = now - self.last_time

        self.get_logger().info(
            f'odom in -> v={v:.3f}, w={w:.3f}, dt={dt:.4f}'
        )
        self.last_time = now

        x = self.state[0]
        y = self.state[1]
        heading = self.state[2]

        distance = v * dt
        turn = w * dt

        new_x = x + distance * np.cos(heading)
        new_y = y + distance * np.sin(heading)
        new_heading = heading + turn

        self.state = np.array([new_x, new_y, new_heading])
        
        self.state[2] = np.arctan2(np.sin(self.state[2]), np.cos(self.state[2]))

    


        G = np.array ([
            [1.0, 0.0, -distance * np.sin(heading)],
            [0.0, 1.0, distance * np.cos(heading)],
            [0.0, 0.0, 1.0],
        ])

      

        Q = np.diag([0.01, 0.01, 0.02])

        self.covariance = G @ self.covariance @ G.T + Q 




        


        self.get_logger().info(f'predictated state -> x={new_x: .3f}, y={new_y:.3f}, heading={new_heading:.3f}'
                               f'| cov diag = {np.diag(self.covariance).round(3)}')
        
        self.publish_tf()

    def aruco_callback(self, msg):

        mx = msg.pose.pose.position.x
        my = msg.pose.pose.position.y

        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        m_heading = 2.0 * np.arctan2 (qz,qw)

        z = np.array([mx, my, m_heading])

        innovation = z - self.state

        innovation[2] = np.arctan2(np.sin(innovation[2]), np.cos(innovation[2]))

        cov6 = np.array(msg.pose.covariance).reshape(6,6)

        R = np.array([
            [cov6[0,0], 0.0, 0.0],
            [0.0, cov6[1,1], 0.0],
            [0.0, 0.0, cov6[5,5]],
        ])

        
        S = self.covariance +R
        K = self.covariance @ np.linalg.inv(S)

        self.state = self.state +K @ innovation

        # wrap the stored heading into a tidy -pi..pi range
        self.state[2] = np.arctan2(np.sin(self.state[2]), np.cos(self.state[2]))

        self.covariance = (np.eye(3) - K) @ self.covariance

        #stamp = msg.header.stamp
        self.last_stamp = msg.header.stamp
        now = self.get_clock().now().nanoseconds / 1e9
        with open(self.ekf_csv_path, mode='a', newline='') as f:
            csv.writer(f).writerow([
                now,
                float(self.state[0]),
                float(self.state[1]),
                0.0,
            ])








        self.get_logger().info(f'Corrected -> x={self.state[0]:.3f}, y={self.state[1]:.3f}, '
                               f'heading= {self.state[2]:.3f} | cov diag = {np.diag(self.covariance).round(3)}')
        
        self.publish_tf()
    

    def publish_tf(self):

        if self.last_stamp is None:
            return

        t = TransformStamped()
        
        t.header.stamp = self.last_stamp
        t.header.frame_id = 'world'
        t.child_frame_id = 'P1_robot0/base_link'

        t.transform.translation.x = self.state[0]
        t.transform.translation.y = self.state[1]
        t.transform.translation.z = 0.0

        heading = self.state[2]
        t.transform.rotation.z = np.sin(heading/ 2.0)
        t.transform.rotation.w = np.cos(heading/ 2.0)

        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = EKFLocalizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
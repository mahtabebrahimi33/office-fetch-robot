import math
import csv
from pathlib import Path
import cv2
import numpy as np
import rclpy

from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from tf2_ros import TransformBroadcaster


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')

        output_dir = Path.home() / '.ros' / 'office_fetch_robot'

        self.declare_parameter('marker_csv_path', '')
        self.declare_parameter(
            'trajectory_csv_path',
            str(output_dir / 'aruco_estimated_trajectory.csv'),
        )
        self.declare_parameter(
            'tag_count_csv_path',
            str(output_dir / 'tag_count_log.csv'),
        )

        marker_path = self.get_parameter('marker_csv_path').value
        if not marker_path:
            raise ValueError('The marker_csv_path parameter is required.')

        self.marker_csv_path = Path(marker_path).expanduser()
        if not self.marker_csv_path.is_file():
            raise FileNotFoundError(
                f'Marker CSV not found: {self.marker_csv_path}'
            )

        self.trajectory_csv_path = Path(
            self.get_parameter('trajectory_csv_path').value
        ).expanduser()
        self.tag_count_csv_path = Path(
            self.get_parameter('tag_count_csv_path').value
        ).expanduser()

        self.trajectory_csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.tag_count_csv_path.parent.mkdir(parents=True, exist_ok=True)
        

        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            '/aruco_pose',
            10
        )  

        self.camera_matrix = None
        self.dist_coeffs = None
        self.trajectory_csv_path.write_text('', encoding='utf-8')   
        self.trajectory_header_written = False

        self.aruco_dict = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_6X6_1000
        )
        self.aruco_params = cv2.aruco.DetectorParameters_create()



        self.marker_world_data = {}
        self.load_marker_world_data()

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.subscription = self.create_subscription(
            Image,
            '/P1_robot0/cam_up/image_raw',
            self.image_callback,
            sensor_qos,
        )

        self.camera_info_subscription = self.create_subscription(
            CameraInfo,
            '/P1_robot0/cam_up/camera_info',
            self.camera_info_callback,
            sensor_qos,
        )

    def load_marker_world_data(self):
        try:
            with self.marker_csv_path.open(mode='r', newline='') as csvfile:
                reader = csv.DictReader(csvfile)

                for row in reader:
                    marker_id = int(row['id'])
                    self.marker_world_data[marker_id] = {
                        'c0': [float(row['c0_x']), float(row['c0_y']), float(row['c0_z'])],
                        'c1': [float(row['c1_x']), float(row['c1_y']), float(row['c1_z'])],
                        'c2': [float(row['c2_x']), float(row['c2_y']), float(row['c2_z'])],
                        'c3': [float(row['c3_x']), float(row['c3_y']), float(row['c3_z'])],
                    }

            self.get_logger().info(
                f'Loaded {len(self.marker_world_data)} markers from CSV'
            )

        except Exception as e:
            self.get_logger().error(f'Failed to load marker world data: {e}')

    def camera_info_callback(self, msg):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d)

            self.get_logger().info(f'Camera matrix K:\n{self.camera_matrix}')
            self.get_logger().info(f'Distortion coefficients D: {self.dist_coeffs}')

    def image_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        gray_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        gray_image = np.ascontiguousarray(gray_image, dtype=np.uint8)

        self.get_logger().info(
            f'Image received: shape={gray_image.shape}, dtype={gray_image.dtype}'
        )

        if self.camera_matrix is None or self.dist_coeffs is None:
            self.get_logger().warn('Waiting for camera info...')
            return

        corners, ids, rejected = cv2.aruco.detectMarkers(
            gray_image,
            self.aruco_dict,
            parameters=self.aruco_params,
        )

        if ids is not None:
            detected_ids = ids.flatten().tolist()
            self.get_logger().info(f'Detected ArUco marker IDs: {detected_ids}')

            image_points = []
            world_points = []

            for i, marker_id in enumerate(detected_ids):
                if marker_id in self.marker_world_data:
                    world_corners = self.marker_world_data[marker_id]

                    marker_world_points = [
                        world_corners['c0'],
                        world_corners['c1'],
                        world_corners['c2'],
                        world_corners['c3'],
                    ]

                    marker_image_points = corners[i][0]

                    world_points.extend(marker_world_points)
                    image_points.extend(marker_image_points)
                
            
            num_tags_used = len(world_points) // 4

            now = self.get_clock().now().nanoseconds / 1e9
            with self.tag_count_csv_path.open(mode='a', newline='') as f:
                csv.writer(f).writerow([now, num_tags_used])

            self.get_logger().info(f'Collected {len(world_points)} 3D world points')
            self.get_logger().info(f'Collected {len(image_points)} 2D image points')

            if len(world_points) >= 4 and len(image_points) >= 4:
                world_points_np = np.array(world_points, dtype=np.float32)
                image_points_np = np.array(image_points, dtype=np.float32)

                success, rvec, tvec = cv2.solvePnP(
                    world_points_np,
                    image_points_np,
                    self.camera_matrix,
                    self.dist_coeffs
                )

                if success:
                    self.get_logger().info(
                        f'PnP camera translation vector tvec: {tvec.flatten()}'
                    )
                    self.get_logger().info(
                        f'PnP camera rotation vector rvec: {rvec.flatten()}'
                    )
                    rotation_matrix, _ = cv2.Rodrigues(rvec)

                    self.get_logger().info(
                        f'Rotation matrix:\n{rotation_matrix}'
                    )

                    camera_position_world = -rotation_matrix.T @ tvec

                    self.get_logger().info(
                        f'Estimated camera position in world: {camera_position_world.flatten()}'
                    )

                    base_to_camera_translation = np.array([[-0.180], [0.048], [0.672]])

                    base_to_camera_rotation = np.array([
                        [0.0, 1.0, 0.0],
                        [-1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0],
                    ])

                    camera_to_base_rotation = base_to_camera_rotation.T

                    robot_position_world = camera_position_world - rotation_matrix.T @ (camera_to_base_rotation @ base_to_camera_translation)
                   
                    robot_rotation_world = rotation_matrix.T @ camera_to_base_rotation

                    robot_yaw = math.atan2(
                        robot_rotation_world[1, 0],
                        robot_rotation_world[0, 0]
                    )

                    self.get_logger().info(
                        f'Estimated robot/base position in world: {robot_position_world.flatten()}'
                    )
                    self.get_logger().info(
                        f'Estimated robot/base yaw: {robot_yaw}'
                    )
                    self.publish_robot_tf(robot_position_world.flatten(), robot_yaw, num_tags_used)
                    self.save_estimated_trajectory_point(robot_position_world.flatten())
                else:
                    self.get_logger().warn('solvePnP failed')
            else:
                self.get_logger().warn('Not enough points for solvePnP')

        else:
            self.get_logger().info('No markers detected')

    def publish_robot_tf(self, robot_position_world, robot_yaw, num_tags_used):
        transform = TransformStamped()

        transform.header.stamp = self.get_clock().now().to_msg()

        transform.header.frame_id = 'world'
        transform.child_frame_id = 'aruco_estimated_base_link'

        transform.transform.translation.x = float(robot_position_world[0])
        transform.transform.translation.y = float(robot_position_world[1])
        transform.transform.translation.z = float(robot_position_world[2])

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sin(robot_yaw / 2.0)
        transform.transform.rotation.w = math.cos(robot_yaw / 2.0)

        #self.tf_broadcaster.sendTransform(transform)   # disabled: EKF now owns world -> base_link
        pose_msg = PoseWithCovarianceStamped()

        pose_msg.header.stamp = transform.header.stamp
        pose_msg.header.frame_id = 'world'

        pose_msg.pose.pose.position.x = transform.transform.translation.x
        pose_msg.pose.pose.position.y = transform.transform.translation.y
        pose_msg.pose.pose.position.z = transform.transform.translation.z

        pose_msg.pose.pose.orientation = transform.transform.rotation

        base_var = 0.01
        
        var = base_var 

        pose_msg.pose.covariance = [
            var, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, var, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, var, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, var, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, var, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, var,
        ]

        self.pose_pub.publish(pose_msg)


    def save_estimated_trajectory_point(self, robot_position_world):
        try:
            file_exists = self.trajectory_header_written

            with open(self.trajectory_csv_path, mode='a', newline='') as csvfile:
                writer = csv.writer(csvfile)

                if not file_exists:
                    writer.writerow(['time_sec', 'estimated_x', 'estimated_y', 'estimated_z'])
                    self.trajectory_header_written = True

                now = self.get_clock().now().nanoseconds / 1e9

                writer.writerow([
                    now,
                    float(robot_position_world[0]),
                    float(robot_position_world[1]),
                    float(robot_position_world[2]),
                ])

        except Exception as e:
            self.get_logger().error(f'Failed to save estimated trajectory point: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

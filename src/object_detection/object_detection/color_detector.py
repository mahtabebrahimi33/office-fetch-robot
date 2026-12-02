
import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool,String
from cv_bridge import CvBridge
from object_detection.object_catalog import OBJECT_CATALOG
from object_detection.shape_classifier import classify_shape

class ColorDetector(Node):

    def __init__(self):
        super().__init__('color_detector')

        self.bridge = CvBridge()
        
        self.target_object = 'red_cube'

        
        self.target_subscriber = self.create_subscription(
            String,
            '/search/target',
            self.target_callback,
            10
        ) 
        self.image_subscriber = self.create_subscription(
            Image,
            '/P1_robot0/cam_front/image_raw',
            self.image_callback,
            qos_profile_sensor_data
        )

        self.detection_publisher = self.create_publisher(
            Bool,
            '/object_detection/detected',
            10
        )

        self.debug_publisher = self.create_publisher(
            Image,
            '/object_detection/debug_image',
            10
        )

        self.get_logger().info('Color detector node started')
    def target_callback(self,msg):
        target =  msg.data
        if target in OBJECT_CATALOG:
            self.target_object = target
            self.get_logger().info(
                f'Target changed to: {target}'
            )
        else:
            self.get_logger().warn(
                f'Unknown target: {target}'
            ) 
    def image_callback(self, msg):

        # Convert ROS image to OpenCV format
        frame = self.bridge.imgmsg_to_cv2(
            msg, desired_encoding='bgr8'
        )

        # Convert BGR image to HSV
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Red appears at both ends of the HSV hue range
        target_properties = OBJECT_CATALOG[self.target_object]
        target_color = target_properties['color']
        if target_color == 'red': 
           lower_red1 = np.array([0, 100, 100])
           upper_red1 = np.array([10, 255, 255])

           lower_red2 = np.array([170, 100, 100])
           upper_red2 = np.array([179, 255, 255])

           mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
           mask2 = cv2.inRange(hsv, lower_red2, upper_red2)

           mask = cv2.bitwise_or(mask1, mask2)
        elif target_color == 'green':
           lower_green = np.array([35, 100, 100])
           upper_green = np.array([85, 255, 255])
           mask = cv2.inRange(hsv, lower_green, upper_green)
        else:
           mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        # Find contours of red regions
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )
        all_contours, hierarchy = cv2.findContours(
            mask,
            cv2.RETR_TREE,
            cv2.CHAIN_APPROX_SIMPLE
        )
        hole_count = 0
        if hierarchy is not None:
            for i, contour_info in enumerate(hierarchy[0]):
                parent_index = contour_info[3]

                if parent_index != -1:
                    hole_area = cv2.contourArea(all_contours[i])
                    if hole_area > 100:
                        hole_count += 1

        self.get_logger().info(
   	    f'Target: {self.target_object}, '
   	    f'Internal contours: {hole_count}',
            throttle_duration_sec=2.0
        )

        detected = False
        target_shape = target_properties['shape']

        for contour in contours:

            area = cv2.contourArea(contour)

            # Ignore very small red regions
            if area < 500:
                continue
            detected_shape = classify_shape(
                contour,
                hole_count=hole_count
            )
            perimeter = cv2.arcLength(contour, True)
            approximation = cv2.approxPolyDP(
                contour, 0.04 * perimeter, True
            )
            corners = len(approximation)
            self.get_logger().info(
 	        f'Target: {self.target_object}, '
	        f'Area: {area:.0f}, '
                f'Corners: {corners}, '
                f'Detected shape: {detected_shape}, '
                f'Expected shape: {target_shape}',
                throttle_duration_sec=2.0
            )
            if detected_shape != target_shape:
                continue

            detected = True

            x, y, w, h = cv2.boundingRect(contour)

            cv2.rectangle(
                frame,
                (x, y),
                (x + w, y + h),
                (0, 255, 0),
                2
            )

            cv2.putText(
                frame,
                f'{self.target_object} detected',
                (x, max(y - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2
            )

        # Publish detection result
        detection_msg = Bool()
        detection_msg.data = detected

        self.detection_publisher.publish(detection_msg)

        # Publish image with detection boxes
        debug_msg = self.bridge.cv2_to_imgmsg(
            frame, encoding='bgr8'
        )
        debug_msg.header = msg.header
        self.debug_publisher.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)

    node = ColorDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

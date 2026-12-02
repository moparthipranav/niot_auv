"""Publish torpedo cutout measurements from the forward camera image."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32MultiArray

from auv_vision.torpedo_detection import (
    annotate_torpedo_detection,
    detect_torpedo_target,
)


class TorpedoDetectionNode(Node):
    """Detect the red heart panel and publish its image-relative pose."""

    def __init__(self):
        super().__init__('torpedo_detection_node')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('target_width_m', 1.8)
        self.declare_parameter('horizontal_fov', 1.2)
        self.declare_parameter('min_red_pixels', 80)
        self.declare_parameter(
            'debug_image_topic', '/vision/torpedo/debug_image'
        )

        self.target_width_m = float(
            self.get_parameter('target_width_m').value
        )
        self.horizontal_fov = float(
            self.get_parameter('horizontal_fov').value
        )
        self.min_red_pixels = int(
            self.get_parameter('min_red_pixels').value
        )
        self.debug_image_topic = str(
            self.get_parameter('debug_image_topic').value
        )
        self.bridge = CvBridge()
        self.found_publisher = self.create_publisher(
            Bool, '/vision/torpedo_found', 10
        )
        self.pose_publisher = self.create_publisher(
            Float32MultiArray, '/vision/torpedo_pose', 10
        )
        self.debug_publisher = self.create_publisher(
            Image, self.debug_image_topic, 10
        )
        self.image_subscription = self.create_subscription(
            Image,
            str(self.get_parameter('image_topic').value),
            self.image_callback,
            10,
        )
        self.get_logger().info(
            f'Listening to camera images and publishing cutout '
            f'measurements on /vision/torpedo_pose; debug image on '
            f'{self.debug_image_topic}.'
        )

    def image_callback(self, image_msg):
        try:
            image = self.bridge.imgmsg_to_cv2(
                image_msg, desired_encoding='bgr8'
            )
            detection = detect_torpedo_target(
                image,
                target_width_m=self.target_width_m,
                horizontal_fov=self.horizontal_fov,
                min_red_pixels=self.min_red_pixels,
            )
            debug_image = annotate_torpedo_detection(image, detection)
            debug_msg = self.bridge.cv2_to_imgmsg(
                debug_image, encoding='bgr8'
            )
            debug_msg.header = image_msg.header
            self.debug_publisher.publish(debug_msg)
        except (CvBridgeError, cv2.error, ValueError) as error:
            self.get_logger().error(f'Torpedo image detection failed: {error}')
            self.found_publisher.publish(Bool(data=False))
            return

        if detection is None:
            self.found_publisher.publish(Bool(data=False))
            return

        self.pose_publisher.publish(
            Float32MultiArray(
                data=[
                    float(detection['x']),
                    float(detection['y']),
                    float(detection['range']),
                ]
            )
        )
        self.found_publisher.publish(Bool(data=True))


def main(args=None):
    rclpy.init(args=args)
    node = TorpedoDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

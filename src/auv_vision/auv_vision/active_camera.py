"""Subscribe to whichever camera the mission planner has made active."""

from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERA_TOPICS = {
    'front': '/vision/front/image',
    'bottom': '/vision/bottom/image',
}
# Only the newest frame is useful when inference is slower than the camera
LATEST_FRAME_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
)


class ActiveCamera:
    """Feed frames from one camera at a time to a callback, and none when idle."""

    def __init__(self, node, image_callback):
        self.name = 'none'
        self._node = node
        self._image_callback = image_callback
        self._subscription = None
        node.create_subscription(String, '/vision/active_camera', self._select, 10)

    def _select(self, msg):
        if msg.data == self.name:
            return
        if msg.data != 'none' and msg.data not in CAMERA_TOPICS:
            self._node.get_logger().error(
                f"Unknown camera '{msg.data}'", throttle_duration_sec=5.0
            )
            return
        if self._subscription is not None:
            self._node.destroy_subscription(self._subscription)
            self._subscription = None
        self.name = msg.data
        if self.name != 'none':
            self._subscription = self._node.create_subscription(
                Image, CAMERA_TOPICS[self.name], self._image_callback, LATEST_FRAME_QOS
            )
        self._node.get_logger().info(
            'Not sending images to YOLO' if self.name == 'none'
            else f'Sending the {self.name} camera to YOLO'
        )

"""Only the camera of the running task may be sent to the YOLO server."""
import threading
import time

import numpy as np
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import Image
from std_msgs.msg import String

from auv_interfaces.msg import TargetDetectionArray
from auv_vision import object_detector

LEVEL = {'front': 50, 'bottom': 200}  # grey level identifying each camera's frames


class FakeYolo:
    """Stands in for the TCP client and records which camera each frame came from."""

    def __init__(self, *_):
        self.frames = []

    def detect(self, image):
        self.frames.append(next(n for n, v in LEVEL.items() if v == image[0, 0, 0]))
        # 40 px right of and 60 px above the image centre
        return [{'class_id': 0, 'class_name': 'buoy', 'confidence': 0.9,
                 'x1': 310, 'y1': 130, 'x2': 410, 'y2': 230}]


class Rig:
    def __init__(self):
        self.detector = object_detector.ObjectDetectionSubscriber()
        self.sent = self.detector.inference_client.frames
        self.targets = []
        self.node = rclpy.create_node('camera_rig')
        self.select_pub = self.node.create_publisher(String, '/vision/active_camera', 10)
        self.image_pubs = {
            name: self.node.create_publisher(Image, f'/vision/{name}/image', 10) for name in LEVEL
        }
        self.node.create_subscription(
            TargetDetectionArray, '/vision/targets', self.targets.append, 10
        )
        self.node.create_timer(0.05, self._publish)
        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.detector)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def _publish(self):
        for name, publisher in self.image_pubs.items():
            msg = Image(height=480, width=640, encoding='bgr8', step=1920)
            msg.header.frame_id = f'{name}_camera'
            msg.data = np.full((480, 640, 3), LEVEL[name], np.uint8).tobytes()
            publisher.publish(msg)

    def select(self, name):
        """Switch camera and return the frames sent to YOLO once the switch has settled."""
        deadline = time.monotonic() + 5.0
        while self.detector.active_camera.name != name:
            assert time.monotonic() < deadline
            self.select_pub.publish(String(data=name))
            time.sleep(0.05)
        time.sleep(0.2)
        self.sent.clear()
        self.targets.clear()
        time.sleep(1.0)
        return set(self.sent)

    def close(self):
        self.executor.shutdown(timeout_sec=2.0)
        self.thread.join(timeout=2.0)
        self.detector.destroy_node()
        self.node.destroy_node()


@pytest.fixture
def rig(monkeypatch):
    monkeypatch.setattr(object_detector, 'InferenceClient', FakeYolo)
    rclpy.init(args=['--ros-args', '-p', 'use_active_camera:=true'], domain_id=89)
    rig = Rig()
    yield rig
    rig.close()
    rclpy.shutdown()


def test_nothing_is_sent_until_a_task_starts(rig):
    time.sleep(1.0)
    assert rig.sent == []


def test_only_the_selected_camera_is_sent(rig):
    assert rig.select('bottom') == {'bottom'}
    assert {t.header.frame_id for t in rig.targets} == {'bottom_camera'}
    assert rig.select('front') == {'front'}
    assert rig.select('none') == set()
    assert rig.select('bottom') == {'bottom'}


def test_unknown_camera_is_ignored(rig):
    assert rig.select('bottom') == {'bottom'}
    rig.select_pub.publish(String(data='sideways'))
    time.sleep(0.3)
    assert rig.detector.active_camera.name == 'bottom'


def test_offsets_use_the_mounting_direction(rig):
    rig.select('front')
    front = rig.targets[-1].detections[0].relative_offset_body
    assert front.x > 1.0 and front.y < 0.0 and front.z > 0.0
    rig.select('bottom')
    bottom = rig.targets[-1].detections[0].relative_offset_body
    # Above the image centre is ahead of the vehicle; the range is now below it
    assert 0.0 < bottom.x < 0.5 and bottom.y < 0.0 and bottom.z < -1.0

import rclpy
from rclpy.executors import ExternalShutdownException
import cv2
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

# Creating a ros2 published node for publishing camera images

class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_publisher')
        
        # Declare the parameters for the node to use
        self.declare_parameter('video_source', '0')
        self.declare_parameter('publish_rate', 30.0) # publishes 30 frames per second

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('frame_id', 'camera_link')

        source = self.get_parameter('video_source').value
        if source.isdecimal():
            source = int(source)
        rate = self.get_parameter('publish_rate').value

        image_topic = self.get_parameter('image_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        # Creating a publisher node on the image topic with queue_size 10 which limits the amount of messages queued messages if the receiver is not accepting them
        self.publisher_ = self.create_publisher(Image, image_topic, 10)

        # Initialize the OpenCV capture device and CvBridge (prefer V4L2 for camera indices/devices)
        if isinstance(source, int) or str(source).startswith('/dev/video'):
            self.cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
            if not self.cap.isOpened():
                self.cap = cv2.VideoCapture(source)
        else:
            self.cap = cv2.VideoCapture(source)
        self.bridge = CvBridge()

        if not self.cap.isOpened():
            self.get_logger().error(f"Failed to open camera/video source: {source}")
            return
        
        timer_period = 1.0 / rate
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.get_logger().info(f"Camera Publisher initialized. Publishing at {rate} FPS on '{image_topic}'...")
    
    def timer_callback(self):   # Creates the message and publishes it.
        ret, frame = self.cap.read()

        if not ret:
            self.get_logger().warn("Frame read failed or end of file reached. Reopening source...")
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            return 
        
        # Converting Opencv numpy arrays into ros2/Image format as ros follows a strict message interface. (Check if you need to add the interface details in the package.xml, setup.config or setup.py files)
        ros_image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8') # color or pixel depth conversion. bgr8 will give color image with blue-green-red color order
        ros_image_msg.header.stamp = self.get_clock().now().to_msg() # Building a header into the ros_image_msg. This indicates the timestamp of the shot taken and published. ROS header
        ros_image_msg.header.frame_id = self.frame_id

        self.publisher_.publish(ros_image_msg)
    
def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher()
    
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Stop / Ctrl+C: a normal exit
    finally:
        if hasattr(node, 'cap') and node.cap is not None:
            node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

        




        

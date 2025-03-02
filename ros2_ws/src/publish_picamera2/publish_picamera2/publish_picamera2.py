import rclpy
from rclpy.node import Node
import rclpy.qos
from sensor_msgs.msg import Image

from picamera2 import Picamera2
import ros2_numpy

FRAME_RATE = 2

class PublishPicamera2(Node):
    def __init__(self):
        super().__init__('publish_picamera2')
        self.logger = rclpy.logging.get_logger('rclpy')

        self.picam2 = Picamera2()
        picam2_config = self.picam2.create_still_configuration({"size": (1640, 1232)})
        self.picam2.align_configuration(picam2_config)
        self.picam2.configure(picam2_config)
        self.picam2.controls.AeEnable = True
        self.picam2.controls.AwbEnable = True
        self.picam2.controls.AeConstraintMode = 2
        self.picam2.controls.Saturation = 1.5
        self.picam2.start()

        # set QoS profile, reliability to best effort
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.image_pub = self.create_publisher(Image, '/image_raw', qos_profile)

    def publish_image(self):
        self.logger.debug("Capturing...")
        frame = self.picam2.capture_array()
        self.logger.debug("Converting to msg...")
        msg = ros2_numpy.msgify(Image, frame, encoding='rgb8')
        self.logger.info("Publishing image...")
        self.image_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    publish_picamera2 = PublishPicamera2()

    while True:
        publish_picamera2.publish_image()

    # Publish image at a rate of FRAME_RATE
    timer_period = 1.0 / FRAME_RATE
    timer = publish_picamera2.create_timer(timer_period, publish_picamera2.publish_image)

    rclpy.spin(publish_picamera2)
    
    publish_picamera2.destroy_node()
    rclpy.shutdown()

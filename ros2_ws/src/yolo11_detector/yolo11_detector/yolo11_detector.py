import time
from os import environ

import ros2_numpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from ultralytics import YOLO


class Yolo11Detector(Node):
    def __init__(self):
        super().__init__('yolo11_detector')
        self.detection_model = YOLO("/home/" + environ['USER'] + "/TurtleBot/ros2_ws/src/yolo11_detector/yolo11_detector/model_v2_ncnn_model", task='detect')
        self.det_image_pub = self.create_publisher(Image, '/ultralytics/detection/image', 10)
        time.sleep(1)
        self.subscription = self.create_subscription(
            Image,
            '/image_raw',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning

    def listener_callback(self, msg):
        array = ros2_numpy.numpify(msg)
        det_result = self.detection_model(array)
        det_annotated = det_result[0].plot(show=False)
        self.det_image_pub.publish(ros2_numpy.msgify(Image, det_annotated, encoding="rgb8"))


def main():
    print('Hi from yolo11_detector.')
    rclpy.init()
    yolo11_detector = Yolo11Detector()
    rclpy.spin(yolo11_detector)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

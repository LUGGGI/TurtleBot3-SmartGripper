import time
from os import environ

import ros2_numpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from ultralytics import YOLO


class Yolo11Detector(Node):
    def __init__(self, with_subscriber=False):
        super().__init__('yolo11_detector')
        self.detection_model = YOLO("/home/" + environ['USER'] + "/TurtleBot/ros2_ws/src/yolo11_detector/yolo11_detector/model_v2n_ncnn_model", task='detect')
        self.det_image_pub = self.create_publisher(Image, '/ultralytics/detection/image', 10)
        time.sleep(1)
        if with_subscriber:
            self.subscription = self.create_subscription(
                Image,
                '/image_raw',
                self.subscriber_callback,
                10)
            self.subscription  # prevent unused variable warning

    def detect(self):
        # det_result = self.detection_model("/home/ros/Documents/image2.png", stream=True)

        det_result = self.detection_model.predict(source=0, stream=True)

        try:
            for result in det_result:
                annotated_img = result.plot(show=False)
                self.det_image_pub.publish(ros2_numpy.msgify(Image, annotated_img, encoding="bgr8"))
        except Exception as e:
            print(e)

    def subscriber_callback(self, msg):
        '''Callback for the subscriber.'''
        array = ros2_numpy.numpify(msg)
        array = array[:, :, ::-1] # reverse the colors (BGR -> RGB)
        det_result = self.detection_model(array)
        det_annotated = det_result[0].plot(show=False)
        self.det_image_pub.publish(ros2_numpy.msgify(Image, det_annotated, encoding="bgr8"))


def main():
    print('Hi from yolo11_detector.')
    rclpy.init()
    with_subscriber = False

    yolo11_detector = Yolo11Detector(with_subscriber)

    if with_subscriber:
        rclpy.spin(yolo11_detector)
        rclpy.shutdown()
    else:
        for i in range(10):
            yolo11_detector.detect()


if __name__ == '__main__':
    main()

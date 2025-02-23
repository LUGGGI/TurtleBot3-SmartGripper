import time
from os import environ

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

import ros2_numpy
from ultralytics import YOLO

from turtlebot_interfaces.srv import BoxDetection


class Yolo11Detector(Node):
    def __init__(self, with_subscriber=False):
        super().__init__('yolo11_detector')
        self.detection_model = YOLO("/home/" + environ['USER'] + "/TurtleBot/ros2_ws/src/yolo11_detector/yolo11_detector/model_v2n_ncnn_model", task='detect')

        self.service = self.create_service(
            BoxDetection,
            'box_detection',
            self.box_detection_callback
        )

        self.det_image_pub = self.create_publisher(Image, '/ultralytics/detection/image', 10)
        time.sleep(1)
        if with_subscriber and False:
            self.subscription = self.create_subscription(
                Image,
                '/image_raw',
                self.subscriber_callback,
                10)
            self.subscription  # prevent unused variable warning

    def box_detection_callback(self, request, response):
        '''Callback for the service.'''
        det_result = self.detection_model("/home/ros/Documents/image2.png", stream=False)

        # det_result = self.detection_model.predict(source=0, stream=True)

        try:
            for result in det_result:
                print("-------------------")
                response.detection_json = result.to_json()
                print(response.detection_json)
                # also publish the annotated image
                annotated_img = result.plot(show=False)
                self.det_image_pub.publish(ros2_numpy.msgify(Image, annotated_img, encoding="bgr8"))

                return response
        except Exception as e:
            print(e)


    def detect(self):
        self.box_detection_callback(None, BoxDetection.Request())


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
    with_subscriber = True

    yolo11_detector = Yolo11Detector(with_subscriber)

    if with_subscriber:
        rclpy.spin(yolo11_detector)
        rclpy.shutdown()
    else:
        for i in range(10):
            yolo11_detector.detect()


if __name__ == '__main__':
    main()

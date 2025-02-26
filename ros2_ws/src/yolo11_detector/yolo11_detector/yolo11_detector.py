import time
from os import environ
import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

import ros2_numpy
from ultralytics import YOLO
from picamera2 import Picamera2

from turtlebot_interfaces.srv import DetectionBoxes
from turtlebot_interfaces.msg import DetectionBox


class Yolo11Detector(Node):
    def __init__(self, with_subscriber=False):
        super().__init__('yolo11_detector')
        self.logger = rclpy.logging.get_logger('rclpy')
        self.detection_model = YOLO("/home/" + environ['USER'] + "/TurtleBot/ros2_ws/src/yolo11_detector/yolo11_detector/model_v2n_ncnn_model", task='detect')

        self.service = self.create_service(
            DetectionBoxes,
            'get_detection_boxes',
            self.box_detection_callback
        )

        # setting up camera
        self.picam2 = Picamera2()
        picam2_config = self.picam2.create_still_configuration({"size": (1640, 1232)})
        self.picam2.align_configuration(picam2_config)
        self.picam2.configure(picam2_config)

        self.det_image_pub = self.create_publisher(Image, '/ultralytics/detection/image', 10)
        self.detect(with_test_img=True)

        if with_subscriber and False:
            self.subscription = self.create_subscription(
                Image,
                '/image_raw',
                self.subscriber_callback,
                10)
            self.subscription  # prevent unused variable warning

        self.logger.info("Yolo11Detector initiated")

    def box_detection_callback(self, request, response):
        '''Callback for the service.'''
        self.logger.info("Recieved service request, detecting boxes...")
        det_boxes = self.convert_to_detection_boxes(self.detect())
        response.num_boxes = det_boxes.num_boxes
        response.boxes = det_boxes.boxes
        return response


    def detect(self, with_publisher=True, with_test_img=False) -> str:
        '''Detect objects in an image.
        
        Args:
            with_publisher: Whether to publish the annotated image.
            
        Returns:
            The detection result in JSON format. (empty string if error)
        '''
        if with_test_img:
            det_result = self.detection_model("/home/" + environ['USER'] +"/TurtleBot/image2.png")
        else:
            self.logger.info("Capturing frame...")
            self.picam2.start()
            frame = self.picam2.capture_array()
            frame = frame[:, :, ::-1]
            self.picam2.stop()
            self.logger.info("Captured frame, running prediction...")
            det_result = self.detection_model.predict(frame)

        try:
            for result in det_result:
                self.logger.info("-------------------")
                if with_publisher:
                    # also publish the annotated image
                    annotated_img = result.plot(show=False)
                    self.det_image_pub.publish(ros2_numpy.msgify(Image, annotated_img, encoding="bgr8"))

                det_results_json = result.to_json()
                self.logger.info(det_results_json)

                return det_results_json
        except Exception as e:
            self.logger.info(e)
            return ""


    def convert_to_detection_boxes(self, det_result_json: str) -> DetectionBoxes:
        '''Convert the detection result in JSON format to DetectionBoxes.
        
        Args:
            det_result_json: The detection result in JSON format.
            
        Returns:
            The detection result in DetectionBoxes format.
        '''
        
        json_dict = json.loads(det_result_json)
        detection_boxes = DetectionBoxes.Response()
        detection_boxes.num_boxes = 0
        for detection in json_dict:
            detection_box = DetectionBox()
            detection_box.name = detection['name']
            detection_box.confidence = detection['confidence']
            box = detection['box']
            detection_box.x_position = (box['x1'] + box['x2']) / 2
            detection_box.y_position = (box['y1'] + box['y2']) / 2
            detection_boxes.boxes.append(detection_box)
            detection_boxes.num_boxes += 1

        return detection_boxes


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

import time
from os import environ
import json

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from sensor_msgs.msg import Image

import ros2_numpy
from ultralytics import YOLO

from turtlebot_interfaces.action import DetGetBoxes
from turtlebot_interfaces.msg import DetectionBox

try:
    from picamera2 import Picamera2
except Exception as e:
    print("Picamera2 not found.")

class Yolo11Detector(Node):
    def __init__(self, with_subscriber=False, with_picamera=False, with_publisher=True):
        super().__init__('yolo11_detector')
        self.with_subscriber = with_subscriber
        self.with_picamera = with_picamera
        self.with_publisher = with_publisher

        self.logger = rclpy.logging.get_logger('rclpy')

        self.detection_model = YOLO("/home/" + environ['USER'] + "/TurtleBot/ros2_ws/src/yolo11_detector/yolo11_detector/model_v3n_ncnn_model", task='detect')

        self.action_server = ActionServer(
            self,
            DetGetBoxes,
            'detection_get_boxes',
            self.det_get_boxes_callback
        )
        if with_picamera:
            # setting up camera
            self.picam2 = None
            self.set_up_camera()
        if with_publisher:
            # set QoS profile, reliability to best effort
            qos_profile = rclpy.qos.QoSProfile(
                reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
                history=rclpy.qos.HistoryPolicy.KEEP_LAST,
                depth=1
            )
            self.det_image_pub = self.create_publisher(Image, '/ultralytics/detection/image', qos_profile)

        if with_subscriber:
            self.image_subscriber = ImageSubscriber()

        self.detect(with_test_img=True)
        self.logger.info("Yolo11Detector initiated")

    def det_get_boxes_callback(self, goal_handle: ServerGoalHandle):
        '''Callback for the action server.'''
        self.logger.info("Received action goal, detecting boxes...")
        result = self.convert_to_detection_boxes(self.detect())

        if result.num_boxes == 0:
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return result

    def detect(self, with_test_img=False) -> str:
        '''Detect objects in an image.
        
        Args:
            with_publisher: Whether to publish the annotated image.
            
        Returns:
            The detection result in JSON format. (empty string if error)
        '''
        if with_test_img or (not self.with_subscriber and not self.with_picamera):
            img = "/home/" + environ['USER'] +"/TurtleBot/image2.png"
        else:
            self.logger.info("Capturing frame...")
            if self.with_picamera:
                self.picam2.start()
                img = self.picam2.capture_array()
                self.picam2.stop()
            else:
                rclpy.spin_once(self.image_subscriber)
                img = self.image_subscriber.frame

            img = img[:, :, ::-1]
        
        self.logger.info("Running prediction...")
        det_result = self.detection_model.predict(img, agnostic_nms=True)

        try:
            for result in det_result:
                self.logger.info("-------------------")
                if self.with_publisher:
                    self.logger.info("Publishing annotated image...")
                    # set confidece threshold to 0.2
                    

                    # also publish the annotated image
                    file_location = "/home/" + environ['USER'] +"/TurtleBot/image.jpg"
                    # annotated_img = result.plot(show=False, save=True, filename=file_location)
                    annotated_img = result.plot(show=False)
                    self.det_image_pub.publish(ros2_numpy.msgify(Image, annotated_img, encoding="bgr8"))

                det_results_json = result.to_json()
                self.logger.info(det_results_json)

                return det_results_json
        except Exception as e:
            self.logger.info(e)
            return ""


    def convert_to_detection_boxes(self, det_result_json: str) -> DetGetBoxes.Result:
        '''Convert the detection result in JSON format to DetectionBoxes.
        
        Args:
            det_result_json: The detection result in JSON format.
            
        Returns:
            The detection result in DetGetBoxes.Result format.
        '''
        
        json_dict = json.loads(det_result_json)
        detection_boxes = DetGetBoxes.Result()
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

    def set_up_camera(self):
        '''Set up the camera.'''
        self.picam2 = Picamera2()
        picam2_config = self.picam2.create_still_configuration({"size": (1640, 1232)})
        self.picam2.align_configuration(picam2_config)
        self.picam2.configure(picam2_config)
        self.picam2.controls.AeEnable = True
        self.picam2.controls.AwbEnable = True
        self.picam2.controls.AeConstraintMode = 2
        self.picam2.controls.Saturation = 1.5
        self.picam2.start()


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.subscription = self.create_subscription(
            Image,
            '/image_raw',
            self.subscriber_callback,
            qos_profile)
        self.subscription  # prevent unused variable warning

        self.frame = None

        logger = rclpy.logging.get_logger('rclpy')
        logger.info("ImageSubscriber initiated")

    def subscriber_callback(self, msg):
        '''Callback for the subscriber.'''
        self.frame = ros2_numpy.numpify(msg)


def main():
    print('Hi from yolo11_detector.')
    rclpy.init()

    yolo11_detector = Yolo11Detector(with_subscriber=False, with_picamera=True, with_publisher=True)

    rclpy.spin(yolo11_detector)
    rclpy.shutdown()


if __name__ == '__main__':
    main()

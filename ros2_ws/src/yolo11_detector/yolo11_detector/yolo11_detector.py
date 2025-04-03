import time
import os
from os import environ
import json

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from sensor_msgs.msg import Image, CompressedImage

from ultralytics import YOLO
from cv_bridge import CvBridge

from turtlebot_interfaces.action import DetGetBoxes
from turtlebot_interfaces.msg import DetectionBox
from std_srvs.srv import SetBool

from .logger import log

# yolo models
PATH_TO_MODEL = "/home/" + environ['USER'] + "/TurtleBot/ros2_ws/src/yolo11_detector/yolo11_detector/"
MODEL = "model_v4n_ncnn_model"

# enable Model testing
MODEL_TESTING = True

# Picamera2
PICAMERA2_FOUND = False
try:
    from picamera2 import Picamera2
    PICAMERA2_FOUND = True
except Exception as e:
    print("Picamera2 not found.")

cv_bridge = CvBridge()

class CaptureImage(Node):

    def __init__(self):
        super().__init__('capture_image')

        self.__picam2 = Picamera2()
        picam2_config = self.__picam2.create_still_configuration({"size": (1640, 1232), "format": "RGB888"})
        self.__picam2.align_configuration(picam2_config)
        self.__picam2.configure(picam2_config)
        self.__picam2.controls.AeEnable = True
        self.__picam2.controls.AwbEnable = True
        self.__picam2.controls.AeConstraintMode = 0
        self.__picam2.controls.Saturation = 1.5
        self.__picam2.start()

        self.get_logger().info("CaptureImage initiated")

    def __del__(self):
        self.get_logger().info("Stopping Picamera2...")
        self.__picam2.stop()

    def capture_image(self):
        self.get_logger().debug("Capturing frame...")
        frame = self.__picam2.capture_array()
        # frame = frame[:, :, ::-1]
        return frame
    
class PublishImage(Node):
    timer = None
    def __init__(self, capture_image: CaptureImage):
        super().__init__('publish_image')

        self.capture_image = capture_image

        # set QoS profile, reliability to best effort
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.RELIABLE,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        # publish annotated image
        self.det_image_pub = self.create_publisher(CompressedImage, '/detection/image/compressed', qos_profile)
        # publish raw image
        self.raw_image_pub = self.create_publisher(CompressedImage, '/image_raw/compressed', qos_profile)
        self.raw_image_pub_control_srv = self.create_service(SetBool, '/image_raw_pub/control', self.raw_image_pub_control_callback)

        self.timer = self.create_timer(1, self.publish_raw_image)
        self.timer.cancel()
        self.get_logger().info("PublishImage initiated")

    def publish_detected_image(self, img):
        '''Publish the detected image.'''
        self.get_logger().debug("Publishing detected image...")
        msg = cv_bridge.cv2_to_compressed_imgmsg(img)
        self.det_image_pub.publish(msg)

    def publish_raw_image(self):
        '''Publish the raw image.'''
        self.get_logger().debug("Publishing raw image...")
        frame = self.capture_image.capture_image()
        msg = cv_bridge.cv2_to_compressed_imgmsg(frame)
        self.raw_image_pub.publish(msg)

    def raw_image_pub_control_callback(self, request, response):
        '''Callback for the raw image publisher control service.'''
        if request.data == True:
            self.timer.reset()
            self.get_logger().info("Resumed publishing raw image.")
        else:
            self.timer.cancel()
            self.get_logger().info("Paused publishing raw image.")
        response.success = True
        return response

class ObjectDetector(Node):
    def __init__(self, capture_image: CaptureImage=None, publish_image: PublishImage=None):
        super().__init__('object_detector')
        self.capture_image = capture_image
        self.publish_image = publish_image
      
        self.detection_model = None
        self.set_model(PATH_TO_MODEL + MODEL)

        self.action_server = ActionServer(
            self,
            DetGetBoxes,
            'detection_get_boxes',
            self.det_get_boxes_callback
        )
        if capture_image is None:
            self.image_subscriber = ImageSubscriber()

        self.get_logger().info("Yolo11Detector initiated")

    def set_model(self, model_path: str):
        '''Set the model to be used for detection.'''
        self.get_logger().info(f"Setting model to {model_path}...")
        self.detection_model = YOLO(model_path, task='detect')

    def test_model(self):
        '''Test the model with a sample image.'''
        self.get_logger().info("Testing model...")
        self.detect(image="/home/" + environ['USER'] +"/TurtleBot/image2.png")


    def det_get_boxes_callback(self, goal_handle: ServerGoalHandle):
        '''Callback for the action server.'''
        self.get_logger().info("Received action goal, detecting boxes...")
        for i in range(2):
            result = self.convert_to_detection_boxes(self.detect())
            if result.num_boxes == 0:
                self.get_logger().info("No boxes detected. Trying again...")
                time.sleep(1)
        if result.num_boxes == 0:
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return result


    def detect(self, image=None) -> str:
        '''Detect objects in an image.
        
        Args:
            with_publisher: Whether to publish the annotated image.
            image: The image to be detected. If None, the image will be captured from the camera or subscriber.
        Returns:
            The detection result in JSON format. (empty string if error)
        '''
        if image:
            frame = image
        else:
            if self.capture_image:
                frame = self.capture_image.capture_image()
            else:
                rclpy.spin_once(self.image_subscriber)
                frame = self.image_subscriber.frame
        
        self.get_logger().info("Running prediction...")
        det_result = self.detection_model.predict(frame, agnostic_nms=True)

        try:
            for result in det_result:
                self.get_logger().info("-------------------")
                if self.publish_image:
                    # get the annotated image
                    annotated_img = result.plot(show=False)
                    # get and save the annotated image
                    # file_location = "/home/" + environ['USER'] +"/TurtleBot/image.jpg"
                    # annotated_img = result.plot(show=False, save=True, filename=file_location)

                    # publish the detected image
                    self.publish_image.publish_detected_image(annotated_img)

                det_results_json = result.to_json()
                self.get_logger().info(det_results_json)

                return det_results_json
        except Exception as e:
            self.get_logger().info(e)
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


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        
        qos_profile = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.subscription = self.create_subscription(
            CompressedImage,
            '/image_raw/compressed',
            self.subscriber_callback,
            qos_profile)
        self.subscription  # prevent unused variable warning

        self.frame = None

        self.get_logger().info("ImageSubscriber initiated")

    def subscriber_callback(self, msg):
        '''Callback for the subscriber.'''
        self.frame = cv_bridge.compressed_imgmsg_to_cv2(msg)
        self.get_logger().info("Received image.")

class DetectorTester:
    def __init__(self):
        self.detector = ObjectDetector()
        self.logger = log

        self.images_dir = "/home/ros/Pictures/blurry.v9i.yolov11/test/images/"

    def test_detection(self, model=MODEL):
        self.logger.info("Testing detection for model: " + model)
        self.logger.info("####################################################################################################")
        
        # set the model 
        self.detector.set_model(PATH_TO_MODEL + model)
        # test the model with a sample image
        self.detector.test_model()

        # get a list of images in directory
        image_files = [f for f in os.listdir(self.images_dir) if f.endswith(('.png', '.jpg', '.jpeg'))]

        # detect objects in each image
        for image_file in image_files:
            image_path = os.path.join(self.images_dir, image_file)
            
            # detect objects in the image
            start_time = time.time()
            result = self.detector.convert_to_detection_boxes(self.detector.detect(image=image_path))
            end_time = time.time()
            elapsed_time_ms = int((end_time - start_time) * 1000)
            
            box_names_and_confidences = ""
            for box in result.boxes:
                box_names_and_confidences += f"{box.name}, {box.confidence:.2f}, "

            self.logger.info(f"{str(image_file.split('.')[0])}, {result.num_boxes}, {elapsed_time_ms}, {box_names_and_confidences}") 

def main():
    print('Hi from yolo11_detector.')
    rclpy.init()
    # signal.signal(signal.SIGINT, signal_handler)

    if MODEL_TESTING:
        tester = DetectorTester()
        tester.test_detection(model="model_v1s_ncnn_model")
        tester.test_detection(model="model_v1n_ncnn_model")
        tester.test_detection(model="model_v2s_ncnn_model")
        tester.test_detection(model="model_v2n_ncnn_model")
        tester.test_detection(model="model_v3s_ncnn_model")
        tester.test_detection(model="model_v3n_ncnn_model")
        tester.test_detection(model="model_v4s_ncnn_model")
        tester.test_detection(model="model_v4n_ncnn_model")
        return

    if PICAMERA2_FOUND:
        capture_image = CaptureImage()
    else:
        capture_image = None
    
    publish_image = None
    publish_image = PublishImage(capture_image)
    object_detector = ObjectDetector(capture_image, publish_image)

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(object_detector)
    if publish_image:
        executor.add_node(publish_image)
    executor.spin()

    rclpy.shutdown()


if __name__ == '__main__':
    main()

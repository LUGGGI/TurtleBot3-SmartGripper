#! /usr/bin/env python3
import math
from time import sleep

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.action.server import ServerGoalHandle
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped, Pose
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from turtlebot_interfaces.srv import NavCommand
from turtlebot_interfaces.action import NavSetInitPose, NavGoToPose

"""
Basic navigation demo to go to pose.
"""
DEBUG = True
MAX_NAVIGATION_TIME = 120.0

class TurtleBot3Navigator(Node):
    def __init__(self):
        super().__init__('turtlebot3_navigator')
        self.navigator = BasicNavigator()

        self._logger = self.get_logger()

        self._logger.info('Creating nav_command service...')
        # self._service = self.create_service(
        #     NavCommand,
        #     'nav_command',
        #     self.nav_command_callback
        # )
        self._nav_set_init_pose_action = ActionServer(
            self,
            NavSetInitPose,
            'nav_set_init_pose',
            self.nav_set_init_pose_callback
        )
        self._nav_go_to_pose_action = ActionServer(
            self,
            NavGoToPose,
            'nav_go_to_pose',
            self.nav_go_to_pose_callback
        )


    def nav_set_init_pose_callback(self, goal_handle: ServerGoalHandle):
        self._logger.info('Setting initial pose to ' + self.get_pose_as_formatted_str(goal_handle.request.pose))   

        result = NavSetInitPose.Result()

        if DEBUG == True:
            feedback_msg = 'DEBUG: Waiting for navigator to activate...'
            self._logger.info(feedback_msg)
            goal_handle.publish_feedback(NavSetInitPose.Feedback(feedback_msg=feedback_msg))
            sleep(1.0)

            feedback_msg = 'DEBUG: Navigator activated!'
            self._logger.info(feedback_msg)
            goal_handle.publish_feedback(NavSetInitPose.Feedback(feedback_msg=feedback_msg))

            result.success = True
            result.result_msg = 'DEBUG: Initial pose set'
            self._logger.info(result.result_msg)
            goal_handle.succeed()
        else:
            try:
                initial_pose = self.get_pose_stamped(goal_handle.request.pose)

                self.navigator.setInitialPose(initial_pose)

                # Activate navigation, if not autostarted. This should be called after setInitialPose()
                # or this will initialize at the origin of the map and update the costmap with bogus readings.
                # If autostart, you should `waitUntilNav2Active()` instead.
                # print('Activating navigator...')
                # self.navigator.lifecycleStartup()
                feedback_msg = 'Waiting for navigator to activate...'
                self._logger.info(feedback_msg)
                goal_handle.publish_feedback(NavSetInitPose.Feedback(feedback_msg=feedback_msg))


                self.navigator.waitUntilNav2Active()
                feedback_msg = 'Navigator activated!'
                self._logger.info(feedback_msg)
                goal_handle.publish_feedback(NavSetInitPose.Feedback(feedback_msg=feedback_msg))
                
                # If desired, you can change or load the map as well
                # self.navigator.changeMap('/home/ros/TurtleBot/map.yaml')
                result.success = True
                result.result_msg = 'Initial pose set'
                self._logger.info(result.result_msg)
                goal_handle.succeed()
            except Exception as e:
                result.success = False
                result.result_msg = f'Failed to set initial pose: {e}'
                self._logger.error(result.result_msg)
                goal_handle.abort()

        return result


    def nav_go_to_pose_callback(self, goal_handle: ServerGoalHandle):
        self._logger.info(f'Going to pose: {self.get_pose_as_formatted_str(goal_handle.request.pose)}...')

        result = NavGoToPose.Result()

        if DEBUG == True:
            for i in range(10):
                feedback_msg = f'DEBUG: Estimated time remaining: {10 - i} s'
                self._logger.info(feedback_msg)
                goal_handle.publish_feedback(NavGoToPose.Feedback(feedback_msg=feedback_msg))
                sleep(1.0)
            result.success = True
            result.result_msg = f'DEBUG: Navigation to {self.get_pose_as_formatted_str(goal_handle.request.pose)} succeeded.'
            self._logger.info(result.result_msg)
            goal_handle.succeed()
        else:
            self.set_initial_pose(goal_handle.request.pose)
            result.success = True
            result.result_msg = f'Navigation to {self.get_pose_as_formatted_str(goal_handle.request.pose)} succeeded.'

            try:
                self.go_to_pose(goal_handle)
                result.success = True
                result.result_msg = f'Navigation to {self.get_pose_as_formatted_str(goal_handle.request.pose)} succeeded.'
                self._logger.info(result.result_msg)
                goal_handle.succeed()
            except (RuntimeError, TypeError) as e:
                result.success = False
                result.result_msg = f'Navigation to {self.get_pose_as_formatted_str(goal_handle.request.pose)} failed with: {e}'
                self._logger.error(result.result_msg)
                goal_handle.abort()
            except TimeoutError as e:
                result.success = False
                result.result_msg = f'Navigation to {self.get_pose_as_formatted_str(goal_handle.request.pose)} timed out with: {e}'
                self._logger.error(result.result_msg)
                goal_handle.canceled()
            
        return result
        
    
    def go_to_pose(self, goal_handle: ServerGoalHandle):
        '''Navigate to a pose.
        
        Args:
            goal_handle: The goal handle to get pose, send feedback and result messages.
            
        Raises:
            RuntimeError: If the goal was canceled or failed.
            TimeoutError: If the goal was canceled due to a timeout.
        '''
        goal_pose = self.get_pose_stamped(goal_handle.request.pose)
        self.navigator.goToPose(goal_pose)
        
        i = 0
        while not self.navigator.isTaskComplete():
            # Do something with the feedback
            i = i + 1
            feedback = self.navigator.getFeedback()
            if feedback and i % 5 == 0:
                estimated_time_remaining_msg = str(
                    'Estimated time of arrival: '
                    + '{0:.0f}'.format(
                        Duration.from_msg(feedback.estimated_time_remaining).nanoseconds
                        / 1e9
                    )
                    + ' s'
                )
                self._logger.info(estimated_time_remaining_msg)
                goal_handle.publish_feedback(NavGoToPose.Feedback(feedback_msg=estimated_time_remaining_msg))
                

                # Some navigation timeout to demo cancellation
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=MAX_NAVIGATION_TIME):
                    self.navigator.cancelTask()
                    msg = 'Cancelling goal due to timeout!'
                    self._logger.warning(msg)
                    goal_handle.publish_feedback(NavGoToPose.Feedback(feedback_msg=msg))
                    break


        # Do something depending on the return code
        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            return
        elif result == TaskResult.CANCELED:
            raise TimeoutError('Goal was canceled!')
        elif result == TaskResult.FAILED:
            raise RuntimeError('Goal failed!')
        else: 
            raise RuntimeError('Goal has an invalid return status!')
        

    def get_pose_as_formatted_str(self, pose: Pose) -> str:
        '''Convert a Pose to a formatted string.
        Args:
            pose: The Pose to convert.
        Returns:
            The Pose as a formatted string.
        '''
        # Convert quaternion to yaw
        q = pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return f'x: {pose.position.x}, y: {pose.position.y}, yaw: {yaw}; q: ({q.x}, {q.y}, {q.z}, {q.w})'
    
    
    def get_pose_stamped(self, pose: Pose) -> PoseStamped:
        '''Convert a Pose to a PoseStamped.
        Args:
            pose: The Pose to convert.
        Returns:
            The PoseStamped.
        '''
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = 'map'
        pose_stamped.header.stamp = self.navigator.get_clock().now().to_msg()
        pose_stamped.pose = pose
        return pose_stamped



def main(args=None):
    rclpy.init(args=args)

    navigator = TurtleBot3Navigator()

    rclpy.spin(navigator)
    rclpy.shutdown()

# def main():
#     rclpy.init()

#     navigator = BasicNavigator()

#     # You may use the navigator to clear or obtain costmaps
#     # navigator.clearAllCostmaps()  # also have clearLocalCostmap() and clearGlobalCostmap()
#     # global_costmap = navigator.getGlobalCostmap()
#     # local_costmap = navigator.getLocalCostmap()

#     # Go to our demos first goal pose
#     goal_pose = PoseStamped()

#     # sanity check a valid path exists
#     # path = navigator.getPath(initial_pose, goal_pose)

#     # navigator.lifecycleShutdown()

#     exit(0)


if __name__ == '__main__':
    main()
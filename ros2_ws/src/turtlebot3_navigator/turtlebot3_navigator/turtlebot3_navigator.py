#! /usr/bin/env python3
import math
from time import sleep

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped, Pose
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from turtlebot_interfaces.srv import NavCommand

"""
Basic navigation demo to go to pose.
"""

class TurtleBot3Navigator(Node):
    def __init__(self):
        super().__init__('turtlebot3_navigator')
        self.navigator = BasicNavigator()

        self._logger = self.get_logger()

        self._logger.info('Creating nav_command service...')
        self._service = self.create_service(
            NavCommand,
            'nav_command',
            self.nav_command_callback
        )


    def nav_command_callback(self, request, response):
        if request.command == 'go_to_pose':
            try:
                self.go_to_pose(request.pose)
            except (RuntimeError, TypeError) as e:
                response.result = False
                response.message = str(e)
            else:
                response.result = True
                response.message = 'success'
            return response
        
        if request.command == 'set_initial_pose':
            self.set_initial_pose(request.pose)
            response.result = True
            response.message = 'initial pose set'
            return response
        
        response.result = False
        response.message = 'Invalid command: ' + request.command
        return response
        
    
    def go_to_pose(self, pose):
        '''Navigate to a pose.
        
        Args:
            pose: The pose to navigate to.
            
        Raises:
            RuntimeError: If the goal was canceled or failed.
        '''
        goal_pose = self.get_pose_stamped(pose)

        self._logger.info('Going to ' + self.get_pose_as_formatted_str(pose))    
        self.navigator.goToPose(goal_pose)
        
        i = 0
        while not self.navigator.isTaskComplete():
            ################################################
            #
            # Implement some code here for your application!
            #
            ################################################

            # Do something with the feedback
            i = i + 1
            feedback = self.navigator.getFeedback()
            if feedback and i % 5 == 0:
                self._logger.info(
                    'Estimated time of arrival: '
                    + '{0:.0f}'.format(
                        Duration.from_msg(feedback.estimated_time_remaining).nanoseconds
                        / 1e9
                    )
                    + ' seconds.'
                )

                # Some navigation timeout to demo cancellation
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=600.0):
                    self.navigator.cancelTask()

                # Some navigation request change to demo preemption
                if Duration.from_msg(feedback.navigation_time) > Duration(seconds=18.0):
                    goal_pose.pose.position.x = 0.0
                    goal_pose.pose.position.y = 0.0
                    self.navigator.goToPose(goal_pose)

        # Do something depending on the return code
        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            self._logger.info('Goal succeeded!')
        elif result == TaskResult.CANCELED:
            self._logger.warning('Goal was canceled!')
            raise RuntimeError('Goal was canceled!')
        elif result == TaskResult.FAILED:
            self._logger.error('Goal failed!')
            raise RuntimeError('Goal failed!')
        else:
            self._logger.error('Goal has an invalid return status!')   
            raise RuntimeError('Goal has an invalid return status!')
        

    def set_initial_pose(self, pose):
        '''Set the initial pose of the robot.
        
        Args:
            pose: The initial pose.
        '''
        initial_pose = self.get_pose_stamped(pose)

        self._logger.info('Setting initial pose to ' + self.get_pose_as_formatted_str(pose))
        self.navigator.setInitialPose(initial_pose)

        # Activate navigation, if not autostarted. This should be called after setInitialPose()
        # or this will initialize at the origin of the map and update the costmap with bogus readings.
        # If autostart, you should `waitUntilNav2Active()` instead.
        # print('Activating navigator...')
        # navigator.lifecycleStartup()
        self._logger.info('Waiting for navigator to activate...')
        self.navigator.waitUntilNav2Active()

        self._logger.info('Navigator activated!')
        
        # If desired, you can change or load the map as well
        # self.navigator.changeMap('/home/ros/TurtleBot/map.yaml')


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

        return f'x: {pose.position.x}, y: {pose.position.y}, yaw: {yaw}'
    
    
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
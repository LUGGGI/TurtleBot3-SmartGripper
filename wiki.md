# Commands for ROS

## Simulation

Default commands find in [tutorial](https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/)

| Explenation                                      | command                                             |
| ------------------------------------------------ | --------------------------------------------------- |
| Slow down physics updater for better performance | gz physics -s 0.01                                  |
| Launch custom file                               | roslaunch ~/.../.../.../launch_file                 |
| Launch house world                               | roslaunch turtlebot3_gazebo turtlebot3_house.launch |

# Setup

* Chose a ROS version (Kinetic, Noetic, Humble etc.) and follow PC setup in [guide](https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/)
* Add the chosen TurtleBot3 model (waffle_pi) to enviroment
  * For one Terminal session: `export TURTLEBOT3_MODEL=waffle_pi`
  * Permanent: Add `export TURTLEBOT3_MODEL=waffle_pi` to `.bashrc` in home directory

# Run

Run roscore

```bash
roscore
```

Bringup on **SBC**

```bash
roslaunch turtlebot3_bringup turtlebot3_robot.launch
```

Bringup on Remote PC

```bash
roslaunch turtlebot3_manipulation_bringup turtlebot3_manipulation_bringup.launch
```

Run move_group Node

```bash
roslaunch turtlebot3_manipulation_moveit_config move_group.launch
```

Run RViz

```bash
roslaunch turtlebot3_manipulation_moveit_config moveit_rviz.launch
```

Run python script

```bash
rosrun python_test move_group_python_test.py
```

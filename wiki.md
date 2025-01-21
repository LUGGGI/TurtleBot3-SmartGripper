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

## Camera

[Tutorial](https://www.youtube.com/watch?v=va7o7wzhEE4)

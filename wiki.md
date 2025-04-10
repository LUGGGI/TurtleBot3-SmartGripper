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

## Camera

Publish as a ros topic: [Tutorial](https://www.youtube.com/watch?v=va7o7wzhEE4)

Install picam2: [Tutorial](https://github.com/raspberrypi/picamera2/issues/563)

## Enable Keepout filters:

[Tutorial](https://docs.nav2.org/tutorials/docs/navigation2_with_keepout_filter.html)

Clone and build the [nav2_costmap_filters_demo](https://github.com/ros-navigation/navigation2_tutorials/tree/rolling/nav2_costmap_filters_demo "nav2_costmap_filters_demo") from the **[navigation2_tutorials](https://github.com/ros-navigation/navigation2_tutorials)** package to get filter publisher and params

```bash
cd ~/turtlebot3_ws/src/; git clone -b humble https://github.com/ros-navigation/navigation2_tutorials.git
cd ~/turtlebot3_ws/; colcon build --symlink-install --packages-select nav2_costmap_filters_demo --parallel-workers 1
```

add a sybolic link to the configured launch file to the `turtlebot3_manipulation_navigation2` package and recompile it

```bash
ln -s ~/TurtleBot/config/navigation2_minifactory.launch.py ~/turtlebot3_ws/src/turtlebot3_manipulation/turtlebot3_manipulation_navigation2/launch/
```

## Get custom manipulation config

add a sybolic link to the configured launch file to the `turtlebot3_manipulation_moveit_config` package and recompile it

```bash
ln -s ~/TurtleBot/config/move_group_minifactory.launch.py ~/turtlebot3_ws/src/turtlebot3_manipulation/turtlebot3_manipulation_moveit_config/launch/
```

## Install autorun for nodes

The service files for that can be found in the services folder. To install them run the `install_services.sh ` script (in the scripts folder) from the repository base (`TurtleBot/`)

```bash
cd ~/TurtleBot; sudo ./scripts/install_services.sh
```

## Compiling of Code

Clone code (should be directly in home dir):

```bash
cd ~/
git clone https://github.tik.uni-stuttgart.de/IAS-MiniFactory/TurtleBot.git
```

Compile the normal way (only the plugin version), second command for low power environments:

```bash
cd ~/TurtleBot/ros2_ws && colcon build --symlink-install
cd ~/TurtleBot/ros2_ws && colcon build --symlink-install --parallel-workers 1
```

To also compile the version that gives a simple executable (2. command turns plugin version off):

```bash
cd ~/TurtleBot/ros2_ws && colcon build --symlink-install --cmake-args -DBUILD_NON_PLUGIN=ON 
cd ~/TurtleBot/ros2_ws && colcon build --symlink-install --cmake-args -DBUILD_NON_PLUGIN=ON  -DBUILD_PLUGIN=OFF
```

# Nodes to run

## Run options

Running with debug output

```bash
 --ros-args --log-level DEBUG --log-level rcl:=INFO --log-level rmw_fastrtps_cpp:=INFO
```

## Control all at once with scripts

```bash
cd ~/TurtleBot; sudo ./scripts/start-all-services.sh
cd ~/TurtleBot; sudo ./scripts/stop-all-services.sh
cd ~/TurtleBot; sudo ./scripts/status-of-all-services.sh
cd ~/TurtleBot; sudo ./scripts/shutdown.sh
```

## Bringup

```bash
ros2 launch turtlebot3_manipulation_bringup hardware.launch.py
```

## Teleop

```bash
ros2 launch turtlebot3_manipulation_moveit_config servo.launch.py
ros2 run turtlebot3_manipulation_teleop turtlebot3_manipulation_teleop
```

## Slam

```bash
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py resolution:=0.05
```

save map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/map
```

## Navigation

```bash
ros2 launch turtlebot3_manipulation_navigation2 navigation2.launch.py map_yaml_file:=$HOME/TurtleBot/map_mf.yaml start_rviz:=true
```

with keepout and specialized config:

```bash
ros2 launch turtlebot3_manipulation_navigation2 navigation2_minifactory.launch.py map_yaml_file:=$HOME/TurtleBot/maps/map_mf.yaml keepout_mask_file:=$HOME/TurtleBot/maps/map_mf_keepout.yaml start_rviz:=false
```

## MoveIt (arm planer)

```bash
ros2 launch turtlebot3_manipulation_moveit_config moveit_core.launch.py
```

without rziv and specialized config:

```bash
ros2 launch turtlebot3_manipulation_moveit_config move_group_minifactory.launch.py
```

## Object detection and Image publishing

```bash
ros2 run yolo11_detector yolo11_detector
```

view images

```bash
ros2 run rqt_image_view rqt_image_view --ros-args --remap _image_transport:=compressed
```

enable or disable raw image publishing

```bash
ros2 service call /image_raw_pub/control std_srvs/srv/SetBool "{data: true}"
ros2 service call /image_raw_pub/control std_srvs/srv/SetBool "{data: false}"
```

## Program (Behavior Tree Executor)

```bash
ros2 run bt_execution_server bt_execution_server --ros-args --log-level rcl:=INFO --log-level rmw_fastrtps_cpp:=INFO --log-level INFO
```

the ros-args are not needed, can set the last info to DEBUG to get more logging

# Running the system with default config

In the default config, all systems except the navigation are autostarted on the turtlebot3.
To get navigation start the following on the remote pc:

```bash
ros2 launch turtlebot3_manipulation_navigation2 navigation2_minifactory.launch.py map_yaml_file:=$HOME/TurtleBot/maps/map_mf.yaml keepout_mask_file:=$HOME/TurtleBot/maps/map_mf_keepout.yaml start_rviz:=false
```

The run the program:

```bash
ros2 run bt_execution_server bt_execution_server
```

## Visualizations

For watching the program start RViz 2 and load the navigation config (`~/turtlebot3 ws/install/turtlebot3_manipulation_navigation2/share/turtlebot3_manipulation_navigation2/rviz/navigation2.rviz`):

```bash
ros2 run rviz2 rviz2
```

For seeing detection images run rqt_image_view

```bash
ros2 run rqt_image_view rqt_image_view --ros-args --remap _image_transport:=compressed
```

Groot2 (see behavior tree): Find executable under `~/Groot2/bin` open `~/TurtleBot/groot_turtlebot.btproj` and see in my_tree the MainTree


The default program will do the following steps:

* Start from start, robot has to be placed there
* Pick RED Product from facotry on the right side and transport to factory on the left side
* Transport WHITE product from left to right factory
* Return to start and stop program

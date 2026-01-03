# TurtleBot Arm Control with Object Detection

This project uses the robot's lidar combined with object detection to locate and grip small cylinders.

It uses ROS 2 and behaviour trees for robot control and YOLOv11 for object detection.

See wiki.md for more details on how to use it.

## Install instructions

1. Clone this repository
2. Install docker
   1. `curl -sSL https://get.docker.com | sh`
   2. `sudo usermod -aG docker $USER`
   3. `sudo systemctl enable docker` 
   3. `sudo reboot now`
3. Build Container
   1. Go to root of TurtleBot repository
   2. Build image `docker build -t turtlebot -f .devcontainer/Dockerfile .`
4. Run docker container `docker run -d --restart unless-stopped --net=host --name turtlebot_main <image>`


## Get Log from running container

1. Get container name `docker ps` should be turtlebot_main
2. View logs `docker logs -f <container_name_or_id>`

## Stop 

1. Get container name `docker ps` should be turtlebot_main
2. Stop container `docker stop <container_name_or_id>`

This will also prevent the container from restarting on boot (because of --restart unless-stopped). Container has to be run again with above command. 

## Build command

To rebuild the packages inside the container. (Has to be run inside the container).

```cd ~/TurtleBot/ros2_ws && colcon build --build-base /home/mf/ros2_ws/build --install-base /home/mf/ros2_ws/install --executor sequential```

## Development

To develop this use vscode with the “Remote Development” Extension.

### Running Groot2

Groot2 is installed into the development container. Start it with

```~/Groot2-v1.6.1-x86_64.AppImage```

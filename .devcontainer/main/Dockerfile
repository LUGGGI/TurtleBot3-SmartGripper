FROM ros:humble
ARG USERNAME=mf
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# Delete user if it exists in container (e.g Ubuntu Noble: ubuntu)
RUN if id -u $USER_UID ; then userdel `id -un $USER_UID` ; fi

# Create the user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    #
    # [Optional] Add sudo support. Omit if you don't need to install software after connecting.
    && apt update \
    && apt install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# Install deps
RUN apt update && apt upgrade -y
RUN apt update && apt install -y \
    python3-pip

RUN apt update && apt install -y \
    ros-humble-cartographer ros-humble-cartographer-ros \
    ros-humble-navigation2 ros-humble-nav2-bringup

RUN apt update && apt install -y \
    python3-colcon-common-extensions

RUN apt update && apt install -y \
    ros-humble-dynamixel-sdk \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-gripper-controllers \
    ros-humble-moveit*

RUN apt update && apt install -y \
    ros-humble-rqt-image-view

# Able to run Groot2 as AppImage
RUN apt update && apt install -y \
    libfuse2 fuse

# Set repository workspace
WORKDIR /home/mf/turtlebot3_ws/src

# Get TurtleBot3 manipulation packages
RUN /bin/bash -c " git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_manipulation.git \
    && rm -rf turtlebot3_manipulation/turtlebot3_manipulation_gazebo"

# Enable Keepout filter for navigation2 and remove unnecessary packages (only keep keepout_filter)
RUN /bin/bash -c "git clone -b humble https://github.com/ros-navigation/navigation2_tutorials.git \
    && cd navigation2_tutorials \
    && rm -rf nav2_gps_waypoint_follower_demo \
    && rm -rf nav2_gradient_costmap_plugin \
    && rm -rf nav2_pure_pursuit_controller \
    && rm -rf nav2_sms_behavior \
    && rm -rf nav2_straightline_planner \
    && rm -rf sam_bot_description"

# Get BehaviorTree.ROS2 package
RUN /bin/bash -c "git clone -b humble https://github.com/BehaviorTree/BehaviorTree.ROS2.git \
    && rm -rf BehaviorTree.ROS2/btcpp_ros2_samples"

# Build TurtleBot3 and dependency packages
WORKDIR /home/mf/turtlebot3_ws
USER $USERNAME
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && rosdep update --rosdistro=humble "
USER root
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && rosdep install -y --from-paths src --ignore-src \
    && colcon build --symlink-install"

# Get Groot2
WORKDIR /home/mf
RUN apt update && apt install -y \
    wget
RUN /bin/bash -c "\
    wget https://s3.us-west-1.amazonaws.com/download.behaviortree.dev/groot2_linux_installer/Groot2-v1.6.1-x86_64.AppImage \
    && chmod +x Groot2-v1.6.1-x86_64.AppImage"


# Install project packages by temporarily copying the workspace and building to a separate install dir (/home/mf/ros2_ws/install)
COPY ros2_ws /home/$USERNAME/TurtleBot/ros2_ws
# get detection_interfaces from Workpiece Detector repo. Repo must be in root directory
COPY WorkpieceDetector/ros2_ws/src/detection_interfaces /home/$USERNAME/TurtleBot/ros2_ws/src/detection_interfaces
WORKDIR /home/$USERNAME/TurtleBot/ros2_ws
# # Install dependencies
USER $USERNAME
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && rosdep update --rosdistro=humble "
USER root
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && rosdep install -y --from-paths src --ignore-src --skip-keys=behaviortree_ros2"
# Build to separate install dir
RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
    && source /home/$USERNAME/turtlebot3_ws/install/setup.bash \
    && colcon build --build-base /home/$USERNAME/ros2_ws/build --install-base /home/$USERNAME/ros2_ws/install  --executor sequential --packages-select detection_interfaces turtlebot_interfaces"
# Clean up
RUN rm -rf /home/$USERNAME/TurtleBot

# Source the workspace
COPY setup.bash /home/$USERNAME/setup.bash
RUN echo "source /home/$USERNAME/setup.bash" >> /home/$USERNAME/.bashrc

# Set default shell to bash
ENV SHELL /bin/bash
ENV USER=$USERNAME

# [Optional] Set the default user. Omit if you want to keep the default as root.
WORKDIR /home/$USERNAME
USER $USERNAME

CMD ["/bin/bash"]
# Main turtlebot build stage
FROM base
    
# Set repository workspace
WORKDIR /home/mf/turtlebot3_ws/src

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

USER $USERNAME
RUN pip install ultralytics


USER root
# Set default shell to bash
ENV SHELL /bin/bash

# ********************************************************
# * Anything else you want to do like clean up goes here *
# ********************************************************

# [Optional] Set the default user. Omit if you want to keep the default as root.
USER $USERNAME
CMD ["/bin/bash"]
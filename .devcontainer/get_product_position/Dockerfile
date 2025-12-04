FROM ejemyr/ros-humble-picamera2:latest
ARG USERNAME=USERNAME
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

# Replace the ros repository with the official one
RUN rm /etc/apt/sources.list.d/ros2-latest.list
RUN apt install -y software-properties-common && add-apt-repository -y universe
RUN apt update && apt install curl -y \
    && export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}') \
    && curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb" \
    && dpkg -i /tmp/ros2-apt-source.deb

# Install deps  
RUN apt update && apt upgrade -y
RUN apt install -y python3-pip

# Set repository workspace
WORKDIR /home/mf/turtlebot3_ws/src

# Get BehaviorTree.ROS2 package
RUN /bin/bash -c "git clone -b humble https://github.com/BehaviorTree/BehaviorTree.ROS2.git \
    && rm -rf BehaviorTree.ROS2/btcpp_ros2_samples"

# Build TurtleBot3 and dependency packages
# WORKDIR /home/mf/turtlebot3_ws
# RUN apt install -y ros-humble-behaviortree-cpp
# USER $USERNAME
# RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
#     && rosdep update --rosdistro=humble "
# USER root
# RUN /bin/bash -c "source /opt/ros/humble/setup.bash \
#     && rosdep install -y --from-paths src --ignore-src \
#     && colcon build --symlink-install"
    
# # Get dependencies for YOLO object detection
# USER $USERNAME
# RUN pip install ultralytics --no-deps
# RUN pip install opencv-python-headless
# RUN pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
# RUN pip install cv_bridge


# # ## Install PiCamera2 ##
# # Install libcamera
# WORKDIR /home/mf
# USER root
# # Installing picamera2 package and dependencies
# RUN apt update && apt install -y \
#     python3 python3-dev python3-pip git python3-jinja2 \
#     libcamera-dev libepoxy-dev libjpeg-dev libtiff5-dev libpng-dev \
#     libboost-dev \
#     libgnutls28-dev openssl pybind11-dev liblttng-ust-dev \
#     qtbase5-dev libqt5core5a libqt5gui5 libqt5widgets5 \
#     cmake ninja-build \
#     python3-yaml python3-ply
#     # libglib2.0-dev libgstreamer-plugins-base1.0-dev # Optional for gstreamer support

# # Install meson via pip as the apt version is outdated
# RUN pip install --no-cache-dir meson

# # Clone and build libcamera
# RUN git clone https://github.com/raspberrypi/libcamera.git --branch v0.5.0
# WORKDIR /home/mf/libcamera
# ENV PATH="/home/$USERNAME/.local/bin:$PATH"
# # For gstreamer support, change -Dgstreamer=enabled
# RUN /bin/bash -c "meson setup build --buildtype=release \
#         -Dpipelines=rpi/vc4,rpi/pisp -Dipas=rpi/vc4,rpi/pisp \
#         -Dv4l2=true -Dgstreamer=disabled -Dtest=false \
#         -Dlc-compliance=disabled -Dcam=disabled -Dqcam=disabled \
#         -Ddocumentation=disabled -Dpycamera=enabled"
# # Append the -j 1 flag to ninja commands to limit the build to a single process. 
# RUN ninja -C build && ninja -C build install

# # Install rpicam-apps
# WORKDIR /home/mf
# RUN apt update && apt install -y \
#     libboost-program-options-dev libdrm-dev libexif-dev
# RUN git clone https://github.com/raspberrypi/rpicam-apps.git --branch v1.5.0
# WORKDIR /home/mf/rpicam-apps
# # For headless operation
# RUN /bin/bash -c "meson setup build -Denable_libav=disabled -Denable_drm=enabled -Denable_egl=disabled -Denable_qt=disabled -Denable_opencv=disabled -Denable_tflite=disabled -Denable_hailo=disabled"
# # For desktop operation
# # RUN /bin/bash -c "meson setup build -Denable_libav=enabled -Denable_drm=enabled -Denable_egl=enabled -Denable_qt=enabled -Denable_opencv=disabled -Denable_tflite=disabled -Denable_hailo=disabled"
# # Append the -j 1 flag to meson commands to limit the build to a single process.
# # RUN /bin/bash -c "meson compile -C build && meson install -C build"
# RUN ldconfig

# # Add Raspberry Pi repository to apt sources
# # RUN echo deb https://archive.raspberrypi.org/debian/ bookworm main | tee /etc/apt/sources.list.d/raspberrypi.list
# # RUN apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys 7FA3303E
# # RUN curl -fsSL https://archive.raspberrypi.org/debian/raspberrypi.gpg.key | gpg --dearmor -o /usr/share/keyrings/raspberrypi-archive-keyring.gpg

# # Install libkms dependencies
# RUN apt update && apt install -y \
#     libfmt-dev libdrm-dev

# # Install kmsxx
# WORKDIR /home/mf
# RUN git clone https://github.com/tomba/kmsxx.git
# WORKDIR /home/mf/kmsxx
# RUN /bin/bash -c "git submodule update --init \
#     && meson build -Dpykms=enabled"
# RUN ninja -C build install

# # Install picamera2
# RUN apt update && apt install -y \
#     libcap-dev
# USER $USERNAME
# RUN pip install --upgrade pip
# # RUN pip install rpi-kms 
# # -C setup-args="-Drepository=https://github.com/tomba/kmsxx.git" -C setup-args="-Drevision=master"
# RUN pip install rpi-libcamera -C setup-args="-Drepository=https://github.com/raspberrypi/libcamera.git" -C setup-args="-Drevision=v0.5.0"
# RUN pip install picamera2
# USER root



# Set default shell to bash
ENV SHELL /bin/bash
ENV USER=$USERNAME

# ********************************************************
# * Anything else you want to do like clean up goes here *
# ********************************************************

# [Optional] Set the default user. Omit if you want to keep the default as root.
USER $USERNAME
CMD ["/bin/bash"]
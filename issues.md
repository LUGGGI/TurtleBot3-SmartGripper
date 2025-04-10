# Issues

## ROS Kinetic

| Issue                                                                                      | solution                                           |
| ------------------------------------------------------------------------------------------ | -------------------------------------------------- |
| When starting gazebo error:<br />what():  locale::facet::_S_create_c_locale name not valid | Add line to etc/default/locale<br />LC_ALL=C.UTF-8 |
|                                                                                            |                                                    |
|                                                                                            |                                                    |

## ROS2 Humble

| Issue                                                                           | solution                                   |
| ------------------------------------------------------------------------------- | ------------------------------------------ |
| Wenn starting gazebo error:<br />turtlebot3 Service %s/spawn_entity unavailable | run:<br />`. /usr/share/gazebo/setup.sh` |

#### autorun bringup on boot

create `~/setup.bash` with enviroment variables

```
sudo apt install ros-humble-robot-upstart
ros2 run robot_upstart install --job ros-bringup --setup ~/setup.bash --symlink turtlebot3_manipulation_bringup/launch/hardware.launch.py
```

create symbolic link to `base.launch.py`

`sudo ln -s ~/turtlebot3_ws/src/turtlebot3_manipulation/turtlebot3_manipulation_bringup/launch/base.launch.py /etc/ros/humble/ros-bringup.d/`

[https://docs.ros.org/en/jade/api/robot_upstart/html/index.html](https://docs.ros.org/en/jade/api/robot_upstart/html/index.html)

### Install of SBC

Might be broken, scroll down for humble setup: [https://emanual.robotis.com/docs/en/platform/turtlebot3/sbc_setup/#sbc-setup](https://emanual.robotis.com/docs/en/platform/turtlebot3/sbc_setup/#sbc-setup)

Select Humble in Version selection at the top.
Use [https://gist.github.com/aarsht7/a354e6aa1a81efdd9d116816c5bc6722](https://gist.github.com/aarsht7/a354e6aa1a81efdd9d116816c5bc6722) instead of point 12-14

**Enable Password ssh authentication**

```
cd /etc/ssh/sshd_config.d
sudo nano 60-cloud-init.conf
PasswordAuthentication yes
```

or in Raspberry Pi imager settings

<!--
```
sudo apt install software-properties-common;
sudo add-apt-repository universe;
sudo apt update && sudo apt install curl -y;
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg;
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null;
sudo apt update;
sudo apt upgrade;

sudo apt install ros-humble-ros-base;
sudo apt install ros-dev-tools;

sudo apt install python3-argcomplete python3-colcon-common-extensions libboost-system-dev build-essential
sudo apt install ros-humble-hls-lfcd-lds-driver
sudo apt install ros-humble-turtlebot3-msgs
sudo apt install ros-humble-dynamixel-sdk
sudo apt install libudev-dev
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
git clone -b humble-devel https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b ros2-devel https://github.com/ROBOTIS-GIT/ld08_driver.git
cd ~/turtlebot3_ws/src/turtlebot3
rm -r turtlebot3_cartographer turtlebot3_navigation2
cd ~/turtlebot3_ws/
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
source ~/.bashrc && colcon build --symlink-install --parallel-workers 1 && cd ~
echo 'source ~/turtlebot3_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc

sudo cp `ros2 pkg prefix turtlebot3_bringup`/share/turtlebot3_bringup/script/99-turtlebot3-cdc.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo 'export ROS_DOMAIN_ID=30 #TURTLEBOT3' >> ~/.bashrc
echo 'export LDS_MODEL=LDS-02' >> ~/.bashrc
source ~/.bashrc

sudo apt install ros-humble-hardware-interface ros-humble-xacro ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-gripper-controllers
cd ~/turtlebot3_ws/src/
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_manipulation.git
cd ~/turtlebot3_ws && colcon build --symlink-install && cd ~

echo 'export OPENCR_PORT=/dev/ttyACM0' >> ~/.bashrc
echo 'export OPENCR_MODEL=turtlebot3_manipulation' >> ~/.bashrc
source ~/.bashrc
rm -rf ./opencr_update.tar.bz2
wget https://github.com/ROBOTIS-GIT/OpenCR-Binaries/raw/master/turtlebot3/ROS2/latest/opencr_update.tar.bz2 && tar -xvf opencr_update.tar.bz2
cd ./opencr_update && ./update.sh $OPENCR_PORT $OPENCR_MODEL.opencr && cd ~
```

sudo apt install ros-humble-cartographer
sudo apt install ros-humble-cartographer-ros
sudo apt install ros-humble-navigation2
sudo apt install ros-humble-nav2-bringup

mkdir -p ~/turtlebot3_ws/src
cd ~/turtlebot3_ws/src/
git clone -b humble https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3.git
sudo apt install python3-colcon-common-extensions
cd ~/turtlebot3_ws
colcon build --symlink-install
echo 'source ~/turtlebot3_ws/install/setup.bash' >> ~/.bashrc
source ~/.bashrc

cd ~/turtlebot3_ws/src/ && git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_manipulation.git; cd ~
cd ~/turtlebot3_ws && colcon build --symlink-install; cd~
-->

# VMWare Config

Network has to be in bridge mode

# Commands

```
ssh ubuntu@ubuntu sudo -S ./shutdown.sh
```



```
terminate called after throwing an instance of 'std::future_error'
  what():  std::future_error: Promise already satisfied
```

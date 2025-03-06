#!/usr/bin/env bash

# export so that it can be started as root
export HOME=/home/ubuntu

source "$HOME"/TurtleBot/setup.bash

# trap "sleep 5" SIGTERM

ros2 launch turtlebot3_manipulation_bringup hardware.launch.py &
pid=$!
echo "pid: ${pid}"

var="stop"
trap "kill -INT ${pid}; echo ${var}; sleep 5; exit 1" SIGTERM
# echo "turtlebot3_manipulation_bringup started"

wait


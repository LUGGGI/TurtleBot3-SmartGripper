#!/usr/bin/env bash
# Should be run as root from the project root directory(TurtleBot/)

# Check if the script is run with sudo
if [ "$EUID" -ne 0 ]; then
  echo "Please run as root"
  exit 1
fi

printf "Stopping bringup and shutting down pi\n"

# Stop all turtlebot services
/home/ubuntu/TurtleBot/scripts/stop-all-services.sh

sleep 2

printf "Goodbye\n"
shutdown now

#!/usr/bin/env bash
# Should be run as root from the project root directory(TurtleBot/)
bringup_service_name="turtlebot_bringup"
bringup_monitor_service_name="turtlebot_bringup_monitor"

# Check if the script is run with sudo
if [ "$EUID" -ne 0 ]; then
  echo "Please run as root"
  exit 1
fi

# Directory containing the service files
SERVICES_DIR="./services"

# Services directory must exist
if [ ! -d "$SERVICES_DIR" ]; then
  echo "Services directory does not exist."
  exit 1
fi

# Reload systemd manager configuration
sudo systemctl daemon-reload

# Enable all the services that were just added
for service in "$SERVICES_DIR"/*.service; 
do
  service_name=$(basename "$service")
  if [ "$service_name" == "$bringup_service_name" ] || [ "$service_name" == "$bringup_monitor_service_name" ]; then
    continue
  fi
  sudo systemctl disable "$service_name"
done

echo "All services except $bringup_service_name have been disabled."
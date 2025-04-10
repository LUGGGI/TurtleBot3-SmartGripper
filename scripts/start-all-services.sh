#!/usr/bin/env bash
# Should be run as root from the project root directory(TurtleBot/)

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

# Stop all the services that are in services directory
for service in "$SERVICES_DIR"/*.service; 
do
  service_name=$(basename "$service")
  sudo systemctl stop "$service_name"
done

# Start all the services that are in services directory
for service in "$SERVICES_DIR"/*.service; 
do
  service_name=$(basename "$service")
  sudo systemctl start "$service_name"
done

echo "All services have been started."
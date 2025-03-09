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

# Destination directory
DEST_DIR="/etc/systemd/system"

# Copy all service files to the destination directory
cp "$SERVICES_DIR"/*.service "$DEST_DIR"

# Reload systemd manager configuration
sudo systemctl daemon-reload

# Enable all the services that were just added
for service in "$SERVICES_DIR"/*.service; 
do
  service_name=$(basename "$service")
  sudo systemctl enable "$service_name"
done

echo "All services have been copied, reloaded, and enabled."
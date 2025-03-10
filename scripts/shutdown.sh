#!/bin/bash

printf "Stopping bringup and shutting down pi\n"

# Stop all turtlebot services
./home/ubuntu/TurtleBot/scripts/stop-all-services.sh

sleep 2

printf "Goodbye\n"
shutdown now

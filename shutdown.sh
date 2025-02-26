#!/bin/bash

printf "Stopping bringup and shutting down pi\n"
# stop bringup service
systemctl stop ros-bringup

printf "bringup stopping, waiting for completion..."

while true; do

	# Find PIDs of ros-bringup-processes
	BRINGUP_PIDS=$(ps aux | grep '[r]os-bringup-start'| awk '{print $2}')

	if [ -z "$BRINGUP_PIDS" ]; then
		printf "\nBringup stoppped, shuting down...\n"
		break;

	else
		printf "."
	fi

	sleep 1

done

sleep 2

printf "Goodbye\n"
shutdown now

#!/usr/bin/env bash

# check if running as root
if [ ${EUID} -ne 0 ]
then
  echo "not running as root"
	exit 1 # this is meant to be run as root
fi

regex1=".*stack smashing detected.*"
regex2=".*Could not contact service /controller_manager/list_controllers.*"

echo "Starting turtlebot-bringup-monitor..." 
journalctl -u turtlebot-bringup -f -n 0 |
while read line
do
    if [[ "$line" =~ $regex1 ]] || [[ "$line" =~ $regex2 ]]; then
        printf "Restarting turtlebot-bringup because of: "
        echo "$line"
        systemctl restart turtlebot-bringup
	      sleep 3
    fi
done

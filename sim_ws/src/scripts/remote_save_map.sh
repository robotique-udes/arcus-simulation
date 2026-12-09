#!/bin/bash
# remote_save_map.sh


ssh arcus@arcus-jetson.local 'bash -ic "ros2 run slam_map_saver slam_map_saver"'
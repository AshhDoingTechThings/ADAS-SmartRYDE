#!/usr/bin/env bash
# Stop every process started by the simulation launch (Gazebo, bridge, Nav2, nodes, RViz).
pkill -INT -f "ros2 launch adas_gazebo_bringup" 2>/dev/null; sleep 3
pkill -9 -f "adas_campus_sim/install" 2>/dev/null
pkill -9 -f "envs/adas_sim/lib/" 2>/dev/null
pkill -9 -f "gz sim" 2>/dev/null
pkill -9 -f "rviz2" 2>/dev/null
sleep 1; echo "[stop_sim] done"

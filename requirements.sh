#!/bin/bash
echo "Installing ROS 2 Jazzy dependencies for AgroSpot Simulation..."

sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-interfaces \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-rviz2 \
  ros-jazzy-cv-bridge \
  ros-jazzy-sensor-msgs \
  ros-jazzy-geometry-msgs \
  python3-opencv \
  python3-numpy \
  git \
  python3-colcon-common-extensions

echo "Dependencies installed successfully!"
echo "To build the workspace, run:"
echo "  colcon build --symlink-install"

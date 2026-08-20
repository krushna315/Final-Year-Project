# AgroSpot Simulation

A ROS 2 (Jazzy) and Gazebo Harmonic simulation of an autonomous 4-wheel agricultural robot (AgroSpot). The robot is designed to navigate through crop fields, detect weeds using computer vision, and trigger simulated localized sprayers.

## Features
- **4-Wheel Differential Drive**: Custom robot chassis with 4-wheel drive and realistic physics.
- **Auto-Steering (Visual Servoing)**: The robot uses its forward-facing camera to detect green crop rows and automatically centers itself in the aisles.
- **Headland U-Turns**: Features a fully autonomous state-machine. Once the robot detects the end of the crop lane, it executes a U-turn and seamlessly enters the adjacent lane.
- **Weed Detection & Spraying**: The robot identifies weeds (red plants) against the dirt/crops, tracks their positions dynamically, and triggers the exact spray nozzle (0-3) on the rear boom when the weed passes underneath.
- **Dynamic Field Generation**: Includes a python generator script to spawn parametric rows of crops and weeds.

---

## Requirements & Setup

This project requires **ROS 2 Jazzy** and **Gazebo Harmonic**.

1. **Clone the repository**:
   ```bash
   git clone https://github.com/krushna315/agri.git
   cd agri
   ```

2. **Install Dependencies**:
   A helper script is provided to install all necessary ROS 2 bridges and OpenCV dependencies.
   ```bash
   ./requirements.sh
   ```

3. **Build the Workspace**:
   ```bash
   colcon build --symlink-install
   ```

---

## Running the Simulation

To launch the full simulation (Gazebo, RViz, and all autonomy nodes):

```bash
source install/setup.bash
ros2 launch agrospot_sim agrospot_launch.py
```

### What to expect:
1. **Gazebo** will open showing the farm with 4 crop rows and scattered red weeds.
2. **RViz2** will open showing the robot's sensor data, TF tree, and the live camera feed with weed bounding boxes.
3. The robot will immediately start driving down the center lane.
4. As it passes over weeds, you will see `[SPRAY TRIGGER]` logs in the terminal, and **blue spray markers** will temporarily appear in RViz to visualize the spray coverage.
5. Upon reaching the end of the 8-meter lane, the robot will drive clear of the crops, turn 180 degrees left, and begin navigating the next lane automatically.

# EMP_BOT

Repository for the **EMP_BOT** 5-axis robotic arm project, containing both the ROS 2 workspace and the microcontroller firmware.

## Repository Structure

```text
EMP_BOT/
├── emp_bot_firmware/   # PlatformIO firmware (Arduino Mega 2560 + RAMPS 1.4)
└── emp_bot_ros2/       # ROS 2 workspace (URDF, Gazebo, controllers, MoveIt 2)
```

### `emp_bot_firmware/`
PlatformIO project targeting `megaatmega2560` (`atmelavr`, Arduino framework):
- `platformio.ini` — Board, `115200` baud serial monitor, and `Servo` library configuration.
- `src/main.cpp` — 5-joint stepper controller for RAMPS 1.4 with sequential NC limit-switch homing (`home`), serial target commands (`j1:...,j2:...`), and Bresenham interpolated motion with per-joint limit-switch crash detection.

### `emp_bot_ros2/`
ROS 2 (`colcon`) workspace containing `src/`, `build/`, and `install/`:
- `src/emp_bot_description` — Robot URDF/Xacro model, STL meshes, Gazebo world/simulation launch, and RViz configuration.
- `src/emp_bot_controller` — `ros2_control` configuration, controller launch files, slider control, and OpenCV color detector scripts.
- `src/emp_bot_moveit` — MoveIt 2 configuration (SRDF, kinematics, joint limits, controllers) and launch files.

# Roomba ROS2 Control System

A modular robot motion control and safety management system developed in C using the ROS 2 RCL API. This project was developed as part of TARS Robotics at the Universitat Politècnica de València (UPV).

## Features

- Closed-loop proportional (P) control using odometry feedback.
- Forward and backward motion of 1 m and full 360° rotations in both directions.
- Independent movement authorization server with a maximum permission validity of 10 seconds.
- Finite-state machine with IDLE, MOVING, BLOCKED and EMERGENCY states.
- Normal stop, latched emergency stop and explicit reset.
- Graphical human-machine interface (HMI) built with SDL2 and FreeType.
- Gazebo simulation, ROS 2 Control and RViz visualization.

## Technology stack

Ubuntu 24.04 · ROS 2 Jazzy · C · RCL · Gazebo Harmonic · SDL2 · FreeType · CMake · Colcon

## Project structure

```text
Roomba_TARS_Project/src/
├── robot_control_c/
│   ├── src/main.c       # Motion control and safety logic
│   ├── src/gestor.c     # Movement authorization server
│   └── src/hmi.c        # Graphical control interface
├── roomba_description/ # Robot model
├── roomba_gazebo/      # Simulation and controller configuration
└── roomba_teleop/      # Original keyboard teleoperation
```

## Build and run

Install ROS 2 Jazzy, the required Gazebo and ROS 2 Control components, and the SDL2 and FreeType development libraries before building.

```bash
git clone https://github.com/Wang-RUIZHE/Roomba-ROS2-Control-C.git
cd Roomba-ROS2-Control-C/Roomba_TARS_Project
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

In four separate terminals, source ROS 2 and the workspace environment, then launch one command per terminal:

```bash
ros2 launch roomba_gazebo sim.launch.py
ros2 run robot_control_c permission_manager
ros2 run robot_control_c robot_control
ros2 run robot_control_c hmi
```

Movement is initially disabled. To authorize or revoke movement, use:

```bash
ros2 service call /set_permission std_srvs/srv/SetBool "{data: true}"
ros2 service call /set_permission std_srvs/srv/SetBool "{data: false}"
```

## Experimental results

During development, a forward-motion test achieved a displacement of 0.995 m against a target of 1.000 m, corresponding to an absolute error of 5 mm (0.5%). All four packages were successfully built in the development environment. Final integrated validation, clean-environment reproducibility and communication failure tests remain to be completed.

## Documentation

[Spanish technical report (PDF)](Roomba_ES.pdf) — system architecture, ROS 2 interfaces, controller parameters, HMI and experimental results.

## Author and acknowledgments

**Wang Ruizhe — UPV / TARS Robotics**

The original Roomba modeling, simulation and teleoperation packages were provided by Enric Talens / TARS Robotics and declare Apache-2.0 licensing. The C motion control, authorization and HMI modules were developed for this project, with ChatGPT used as programming assistance for the HMI.

This system is intended for simulation and educational use. Its software emergency stop is not a certified hardware safety mechanism.

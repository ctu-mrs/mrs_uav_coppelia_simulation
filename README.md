# Coppelia Simulation

## Installation

1. Install CoppeliaSim EDU V4.10.0 into `/opt/coppelia-sim-edu`, e.g., using the [coppelia_sim_edu](https://github.com/ctu-mrs/coppelia_sim_edu) package.
2. Install the MRS Coppelia pack
```bash
sudo apt install -y ros-${ROS_DISTRO}-mrs-uav-coppelia-simulation
```

The simROS2 plugin bundled with CoppeliaSim does not support the `mrs_msgs` interfaces used by the scene scripts.
The `coppelia_sim_edu` package rebuilds it automatically; to do it manually, run `sudo coppelia-sim-build-ros2-plugin`.

## Contents for this repository

- The folder `./mrs_uav_coppelia_simulation/coppelia_resources` contains the Coppelia _scene_ file, the `controller.lua` for the embedded UAV controller, and the `clock.lua` for the ROS clock publisher.
- The folder `./mrs_uav_coppelia_api` contains the [API Plugin](https://github.com/ctu-mrs/mrs_uav_hw_api) that interfaces the simulator to the [MRS UAV System](https://github.com/ctu-mrs/mrs_uav_system).

## How To Start

Start the Tmuxinator session in `./mrs_uav_coppelia_simulation/tmux`.

# (Development remarks) Binding custom scripts from the scene

`/uav1` and `/ClockPublisher` have Lua _simulation_ scripts containing `require('controller')` and `require('clock')`, which load the files from the scene's directory.

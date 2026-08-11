# Curvature-Aware Pure Pursuit Controller for ROS1
Pure Pursuit Path Tracking Controller for ROS (Modified from [here](https://github.com/reso1/PurePursuitControllerROS)), tested on skid-steer vehicles, both in simulation ([Clearpath Jackal](https://github.com/jackal/jackal_simulator)) and a real-world robot ([Fraunhofer IPA CURTmini](https://designawards.core77.com/Robotics/119848/Curt-Mini-Maxi)).
![](images/rviz.png)

## Environment:
- Ubuntu 20.04
- ROS Noetic (tested in a Docker container using the [osrf:ros:noetic-desktop-full-focal](https://hub.docker.com/layers/osrf/ros/noetic-desktop-full-focal/images/sha256-4a808353194a906ba64290990bbd4ba8882f42a4e9f567677e480147f0391d17) image with no extra dependencies)


## Requirements:
1. **tf from map to base_link**, which can be obtained using [our own version of iG-LIO](https://github.com/Forestry-Robotics-UC/ig_lio).


## Usage:

### Configuration:

**See pure_pursuit_controller.yaml**

### Launch:
0. Make .py Executable
```bash 
    $chmod +x [path_to_your_workspace]/scripts/show_trajectory.py
```

1. Run the Pure Pursuit Controller:

```bash 
    $roslaunch pure_pursuit_controller pure_pursuit.launch
```

### Tuning:
In general, the required tuning revolves around topic names, control/publishing frequencies and 4 main parameters:

- ld_min: minimum lookahead distance (lower clamp value for the curvature-aware lookahead computation);
- ld_max: maximum lookahead distance;
- curvature_threshold: essentially encodes how sharp turns can be before the controller adopts a more conservative behavior (higher values represent higher tolerance)
- target_velocity: linear velocity we want the robot to maintain.

## Reference:

- [Pure-Pursuit Controller ROS](https://github.com/reso1/PurePursuitControllerROS)
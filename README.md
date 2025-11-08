# ros2_motion_primitives

Motion Primitives implements basic translational and rotational movements based on the robot’s odometry through an action interface. 

<p align="center">
<img src="docs/img/motion-primitives.gif" alt="alt text" width="720"/>
</p>

This package is designed to be robot-agnostic and can be integrated into any mobile robot platform. It uses a PID controller to achieve smooth and precise motion, allowing dynamically fine-grained tuning of control parameters. The node is built as a lifecycle node.

## 1. Installation

### 1.1 Setup

Create the workspace:
```
mkdir -p ~/ros2_ws/src 
cd ~/ros2_ws/src
```

Install dependencies:
```
cd ~/ros2_ws
rosdep update && rosdep install --from-paths src --ignore-src -y -r --rosdistro jazzy
```

Build the repository:
```
colcon build --symlink-install
source install/setup.bash
```

### 1.2 Simulation (optional)

For first-time users, it is recommended to install the `nano_atom` simulation to test this
package. For any other environment, ensure that namespace and all topics are correctly remapped in `motion_primitives.launch.py` and `motion_primitives.yaml`.

| Simulator | Package | Instructions |
|-----------|---------|--------------|
| <a href="robotnik_gazebo_ignition/README.md"><img src="docs/img/gazebo-logo.png" alt="Gazebo Logo" height=50></a> | `nano_atom` | [README](https://github.com/RoboticArts/nano_atom) |

## 2. Bringup

Set and source the repository:
```
cd ~/ros2_ws
source install/setup.bash
```

Launch `nano_atom` or any other robot:

```
ros2 launch nano_atom_base base.launch.py
```

Launch `motion_primitives` using `robot` as namespace::

```
ros2 launch motion_primitives motion_primitives.launch.py ns:=robot
```

Send action to move the robot forward `0.2` meters:

```
ros2 action send_goal /robot/move motion_primitives_msgs/action/Move "type: 0
target: 0.2
speed: 0.0" --feedback
```

## 3. Usage

The `move` action allows to set the movement of the robot. These are the parameters:

| Name  | Description  |
|-----|-----|
|type | Axis along which the robot should move. |
|target |Desired relative displacement (in meters or radians, depending on the axis). |
|speed | Maximum speed to apply during the motion. |

Additionally, the `type` field defines the motion axis or rotation mode, as described below:

| Type  | Value  | Description  |
|-----|-----|-----|
| 0| X| Move the robot along the X axis |
| 1| Y| Move the robot along the Y axis |
| 2| THETA| Rotates the robot around its yaw axis. |

In ths example the robot turns `0.785` radians:

```
ros2 action send_goal /robot/move motion_primitives_msgs/action/Move "type: 2
target: 0.785
speed: 0.0" --feedback
```

## 3. Node interface

### Publishers

- **`cmd_vel`** (`geometry_msgs/msg/TwistStamped`)  
  Publishes velocity commands to the robot base.  

- **`~/state`** (`motion_primitives_msgs/msg/State`)  
  Publishes internal PID state, including the active axis, setpoint, input, and output command.  

### Subscribers

- **`odom`** (`nav_msgs/msg/Odometry`)  
  Subscribes to odometry data to estimate position and orientation.  

### Actions

- **`move`** — Uses the `motion_primitives_msgs/action/Move` interface.  
  Allows commanding a relative movement along one of the robot’s axes.  

### Parameters

- **`cmd_vel`** *(string, default: `"cmd_vel"`)* — Velocity command topic.  
- **`odom`** *(string, default: `"odom"`)* — Odometry topic.  
- **`update_rate`** *(double, default: `20.0`)* — Control loop frequency in Hz.  
- **`pid.kp`** *(double, default: `1.0`)* — Proportional gain.  
- **`pid.ki`** *(double, default: `0.0`)* — Integral gain.  
- **`pid.kd`** *(double, default: `0.0`)* — Derivative gain.  
- **`xy_goal_tolerance`** *(double, default: `0.01`)* — Position tolerance in meters.  
- **`yaw_goal_tolerance`** *(double, default: `0.01`)* — Orientation tolerance in radians.  
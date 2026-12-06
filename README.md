# Pick and Place Robotic Arm (ROS 2 Jazzy + Gazebo Sim + Arduino)

This repository contains the ROS 2 Jazzy packages for simulating and controlling a Pick and Place robotic arm using Gazebo Sim, a `/pick_and_place` action server (`0 -> 1 -> 2 -> 3` state machine), and a serial bridge node driving Arduino servos.

## Workspace & Packages

- `pick_and_place_interfaces`: Custom action definition (`PickAndPlace.action`).
- `pick_and_place_description`: URDF model (`robot.urdf`), `controllers.yaml`, world files, and `sim.launch.py`.
- `pick_and_place_controller`: Kinematics (`kinematics.py`), action server (`pick_and_place_server.py`), and serial bridge (`trajectory_to_serial.py`).

## 1. Build & Source the Workspace

Run these commands whenever you add or modify code in the workspace:

```bash
cd ~/mechatronics_ws
colcon build --symlink-install
source install/setup.bash
```

To build only a specific package:

```bash
cd ~/mechatronics_ws
colcon build --packages-select pick_and_place_controller --symlink-install
source install/setup.bash
```

## 2. Launch Gazebo Simulation

In **Terminal 1**:

```bash
source ~/mechatronics_ws/install/setup.bash
ros2 launch pick_and_place_description sim.launch.py
```

Optional verification commands (in a separate sourced terminal):

```bash
# Check active controllers
ros2 control list_controllers

# Check joint states
ros2 topic echo /joint_states --once
```

## 3. Run the Pick and Place Action Server

In **Terminal 2**:

```bash
source ~/mechatronics_ws/install/setup.bash
ros2 run pick_and_place_controller pick_and_place_server
```

Verify the action server is advertised:

```bash
ros2 action list
```

## 4. Test the State Machine & Feedback (`0 -> 1 -> 2 -> 3`)

In **Terminal 3**, send a goal with `--feedback` to observe status transitions (`0`, `1`, `2`, `3`), distance in `mm`, and final `success: true`:

```bash
source ~/mechatronics_ws/install/setup.bash
ros2 action send_goal --feedback /pick_and_place pick_and_place_interfaces/action/PickAndPlace "{pick_pose: {position: {x: 0.40049997, y: 0.0, z: 0.08616170}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, drop_pose: {position: {x: 0.39511879, y: 0.0, z: 0.10616388}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}"
```

## 5. Run the Serial Bridge (2-Servo Demo)

### A. Dry-Run Test (No Arduino Required)

In **Terminal 4**:

```bash
source ~/mechatronics_ws/install/setup.bash
ros2 run pick_and_place_controller trajectory_to_serial --ros-args -p dry_run:=true
```

Then send the `ros2 action send_goal` command from Section 4 and verify `[DRY_RUN] -> J1:...,J2:...` logs appear as trajectory messages are published.

### B. Hardware Test with Arduino (2 Servos: `joint1`, `joint2`)

1. Flash the 2-servo Arduino sketch (`servo_bridge_2.ino`) at `115200` baud.
2. Connect servo signal pins (e.g., pins `3` and `5`) and ensure **common GND** between Arduino and the servo power supply (use an external 5V supply for servos rather than drawing heavy servo current from the Arduino 5V pin).
3. Check the serial port name:

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

4. Run the serial bridge node on your port (e.g., `/dev/ttyUSB0`):

```bash
source ~/mechatronics_ws/install/setup.bash
ros2 run pick_and_place_controller trajectory_to_serial --ros-args -p port:=/dev/ttyUSB0 -p baudrate:=115200
```

5. Send the action goal from Section 4 to drive both Gazebo and the physical servos end-to-end.


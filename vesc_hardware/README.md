# vesc_hardware

ROS 2 hardware interface component for VESC (Vedder Electronic Speed Controller) motor controllers, compatible with the `ros2_control` framework.

## Overview

This package provides a hardware interface plugin that allows VESC motor controllers to be used seamlessly with `ros2_control`. It handles communication with the VESC, converts between VESC units (degrees, ERPM) and standard ROS units (radians, radians/second), and supports both position and velocity control modes.

## Hardware Parameters

The following parameters are configured in your robot's URDF/XACRO file within the `<hardware>` tag:

### Required Parameters

| Parameter | Type | Description |
|-----------|------|-------------|
| `device` | string | Serial port device path for VESC communication (e.g., `/dev/ttyACM0`, `/dev/ttyUSB0`) |

### Optional Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `gear_ratio` | double | `1.0` | Gear ratio between the motor and the output shaft. For a reduction gearbox with ratio N:1, set this to N. |
| `pole_pairs` | int | `1` | Number of motor pole pairs, used to convert ERPM (electrical RPM) to mechanical RPM. For a motor with P poles, pole_pairs = P/2. |
| `polling_frequency` | double | `50.0` | Telemetry polling rate in Hz. Polling is independent of the controller update rate so the serial link is not oversubscribed. |
| `publish_raw_state` | bool | `false` | Publish the raw `vesc_msgs/VescState` on `~/vesc_state` and `vesc_msgs/VescImuStamped` on `~/vesc_imu`. |

## Supported Interfaces

A single hardware component drives one motor joint, an optional servo joint and an optional IMU sensor. Each component must declare interfaces from a single group:

- A motor joint can only request one command interface at a time, since the VESC can only be commanded in one control mode.
- A joint or sensor may declare state interfaces without any command interface.

### Motor Joint

State interfaces (all in motor shaft units unless noted):

- `position` - Motor position in radians.
- `velocity` - Motor velocity in radians/second.
- `average_id`, `average_iq` - Average D/Q axis currents in amperes.
- `average_vd`, `average_vq` - Average D/Q axis voltages in volts.
- `duty_cycle` - Duty cycle, unitless.

Command interfaces (declare exactly one):

- `position` - Position command in radians.
- `velocity` - Velocity command in radians/second.
- `duty_cycle` - Duty cycle command, clamped to `[0, 1]`.
- `current` - Current command in amperes.
- `brake` - Braking current in amperes.

### Servo Joint

- `servo` (state and command) - Normalized servo position in `[0, 1]`. The VESC cannot read the servo back, so the state mirrors the last command.

### IMU Sensor

The IMU interfaces have to be declared individually, since the framework exports exactly the interfaces listed in the URDF:

- `orientation.x`, `orientation.y`, `orientation.z`, `orientation.w` - Orientation quaternion, unitless.
- `euler_angles.roll`, `euler_angles.pitch`, `euler_angles.yaw` - Euler angles in radians.
- `angular_velocity.x`, `angular_velocity.y`, `angular_velocity.z` - Angular velocity in radians/second.
- `linear_acceleration.x`, `linear_acceleration.y`, `linear_acceleration.z` - Linear acceleration in meters/second².
- `magnetic_field.x`, `magnetic_field.y`, `magnetic_field.z` - Magnetic field in raw VESC units.

## URDF Configuration Example

### Basic Configuration (Direct Drive Motor)

```xml
<ros2_control name="vesc_system" type="system">
  <hardware>
    <plugin>vesc_hardware/VescHardware</plugin>
    <param name="device">/dev/ttyACM0</param>
  </hardware>

  <joint name="wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

### Advanced Configuration (Geared Motor)

```xml
<ros2_control name="vesc_system" type="system">
  <hardware>
    <plugin>vesc_hardware/VescHardware</plugin>
    <param name="device">/dev/ttyACM0</param>
    <param name="gear_ratio">14.0</param>  <!-- 14:1 reduction gearbox -->
    <param name="pole_pairs">7</param>     <!-- 14-pole motor -->
  </hardware>

  <joint name="wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

### Position Control Example

```xml
<ros2_control name="vesc_system" type="system">
  <hardware>
    <plugin>vesc_hardware/VescHardware</plugin>
    <param name="device">/dev/ttyACM0</param>
    <param name="gear_ratio">50.0</param>  <!-- High reduction for position control -->
    <param name="pole_pairs">7</param>
  </hardware>

  <joint name="actuator_joint">
    <command_interface name="position"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>
```

## License

Copyright 2026 Ekumen, Inc.

This software is licensed under the BSD 3-Clause License. See the LICENSE file for details.

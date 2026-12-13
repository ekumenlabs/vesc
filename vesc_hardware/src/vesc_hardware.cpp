// Copyright 2026 Ekumen, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Ekumen, Inc. nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "vesc_hardware/vesc_hardware.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vesc_driver/vesc_packet.hpp"

namespace
{

// Custom control interfaces
constexpr char CUSTOM_HW_IF_DUTY_CYCLE[] = "duty_cycle";
constexpr char CUSTOM_HW_IF_SERVO[] = "servo";
constexpr char CUSTOM_HW_IF_BRAKE[] = "brake";

// Motor current and voltage interface names
constexpr char CUSTOM_HW_IF_AVG_ID[] = "average_id";
constexpr char CUSTOM_HW_IF_AVG_IQ[] = "average_iq";
constexpr char CUSTOM_HW_IF_AVG_VD[] = "average_vd";
constexpr char CUSTOM_HW_IF_AVG_VQ[] = "average_vq";

// IMU sensor interface names - Quaternion orientation
constexpr char CUSTOM_HW_IF_ORIENTATION_X[] = "orientation.x";
constexpr char CUSTOM_HW_IF_ORIENTATION_Y[] = "orientation.y";
constexpr char CUSTOM_HW_IF_ORIENTATION_Z[] = "orientation.z";
constexpr char CUSTOM_HW_IF_ORIENTATION_W[] = "orientation.w";

// IMU sensor interface names - Euler angles
constexpr char CUSTOM_HW_IF_ROLL[] = "euler_angles.roll";
constexpr char CUSTOM_HW_IF_PITCH[] = "euler_angles.pitch";
constexpr char CUSTOM_HW_IF_YAW[] = "euler_angles.yaw";

// IMU sensor interface names - Angular velocity
constexpr char CUSTOM_HW_IF_ANGULAR_VELOCITY_X[] = "angular_velocity.x";
constexpr char CUSTOM_HW_IF_ANGULAR_VELOCITY_Y[] = "angular_velocity.y";
constexpr char CUSTOM_HW_IF_ANGULAR_VELOCITY_Z[] = "angular_velocity.z";

// IMU sensor interface names - Linear acceleration
constexpr char CUSTOM_HW_IF_LINEAR_ACCELERATION_X[] = "linear_acceleration.x";
constexpr char CUSTOM_HW_IF_LINEAR_ACCELERATION_Y[] = "linear_acceleration.y";
constexpr char CUSTOM_HW_IF_LINEAR_ACCELERATION_Z[] = "linear_acceleration.z";

// IMU sensor interface names - Magnetic field
constexpr char CUSTOM_HW_IF_MAGNETIC_FIELD_X[] = "magnetic_field.x";
constexpr char CUSTOM_HW_IF_MAGNETIC_FIELD_Y[] = "magnetic_field.y";
constexpr char CUSTOM_HW_IF_MAGNETIC_FIELD_Z[] = "magnetic_field.z";
}  // namespace

namespace vesc_hardware
{
hardware_interface::CallbackReturn VescHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Read hardware parameters
  auto it_device = info_.hardware_parameters.find("device");
  if (it_device == info_.hardware_parameters.end()) {
    RCLCPP_FATAL(get_logger(),
                 "Parameter 'device' not found in hardware parameters");
    return hardware_interface::CallbackReturn::ERROR;
  }
  device_ = it_device->second;

  // Read optional gear ratio parameter (default: 1.0)
  auto it_gear_ratio = info_.hardware_parameters.find("gear_ratio");
  if (it_gear_ratio != info_.hardware_parameters.end()) {
    gear_ratio_ = std::stod(it_gear_ratio->second);
  } else {
    gear_ratio_ = 1.0;
  }

  // Read optional pole pairs parameter (default: 1)
  auto it_pole_pairs = info_.hardware_parameters.find("pole_pairs");
  if (it_pole_pairs != info_.hardware_parameters.end()) {
    pole_pairs_ = std::stoi(it_pole_pairs->second);
  } else {
    pole_pairs_ = 1;
  }

  // Read optional telemetry polling frequency parameter (default: 50 Hz)
  auto it_polling_frequency = info_.hardware_parameters.find("polling_frequency");
  if (it_polling_frequency != info_.hardware_parameters.end()) {
    polling_frequency_ = std::stod(it_polling_frequency->second);
  } else {
    polling_frequency_ = 50.0;
  }
  if (polling_frequency_ <= 0.0) {
    RCLCPP_FATAL(get_logger(), "Parameter 'polling_frequency' must be positive");
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Read optional publish_raw_state parameter (default: false)
  auto it_publish_raw_state = info_.hardware_parameters.find("publish_raw_state");
  if (it_publish_raw_state != info_.hardware_parameters.end()) {
    publish_raw_state_ = (it_publish_raw_state->second == "true" ||
      it_publish_raw_state->second == "1");
  } else {
    publish_raw_state_ = false;
  }

  RCLCPP_INFO(get_logger(), "Configured device: %s", device_.c_str());
  RCLCPP_INFO(get_logger(), "Gear ratio: %.2f, Pole pairs: %d", gear_ratio_,
              pole_pairs_);
  RCLCPP_INFO(get_logger(), "Polling frequency: %.1f Hz", polling_frequency_);
  RCLCPP_INFO(get_logger(), "Publish raw state: %s", publish_raw_state_ ? "true" : "false");

  // Initialize list of supported interfaces
  populate_state_definitions();
  populate_command_definitions();

  auto validate_component = [this](
    const hardware_interface::ComponentInfo & component,
    ComponentType type) {
      // Validate and mark requested state interfaces
      if ((validate_and_mark_requested_state_interfaces(component) !=
        hardware_interface::CallbackReturn::SUCCESS) ||
        (validate_and_mark_requested_command_interfaces(component) !=
        hardware_interface::CallbackReturn::SUCCESS) ||
        (validate_status_and_command_mix(
        component, type) != hardware_interface::CallbackReturn::SUCCESS))
      {
        return hardware_interface::CallbackReturn::ERROR;
      }
      return hardware_interface::CallbackReturn::SUCCESS;
    };

  // process joints
  for (const auto & component : info_.joints) {
    if (validate_component(
        component, VescHardware::ComponentType::JOINT) !=
      hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // process sensors
  for (const auto & component : info_.sensors) {
    if (validate_component(
        component, VescHardware::ComponentType::SENSOR) !=
      hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Initialize command storage
  hw_command_servo_ = 0.0;

  // Create publisher for hardware values (only if enabled)
  if (publish_raw_state_) {
    hardware_values_publisher_ =
      get_node()->create_publisher<vesc_msgs::msg::VescState>(
        "~/vesc_state", 10);

    // Create realtime publisher wrapper
    realtime_hardware_values_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<
          vesc_msgs::msg::VescState>>(
          hardware_values_publisher_);

    // Create publisher for IMU data
    imu_publisher_ =
      get_node()->create_publisher<vesc_msgs::msg::VescImuStamped>(
        "~/vesc_imu", 10);

    // Create realtime publisher wrapper
    realtime_imu_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<
          vesc_msgs::msg::VescImuStamped>>(
          imu_publisher_);
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
VescHardware::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Configuring VESC hardware interface...");

  // Log which interfaces are active
  RCLCPP_INFO(get_logger(), "Active state interfaces:");
  for (const auto & [name, data] : state_interfaces_) {
    if (data.requested) {
      RCLCPP_INFO(get_logger(), "  - %s", name.c_str());
    }
  }
  RCLCPP_INFO(get_logger(), "Active command interfaces:");
  for (const auto & [name, data] : command_interfaces_) {
    if (data.requested) {
      RCLCPP_INFO(get_logger(), "  - %s", name.c_str());
    }
  }

  // Reset values when configuring hardware (only for requested interfaces)
  for (const auto &[name, descr] : joint_state_interfaces_) {
    set_state(name, 0.0);
  }
  for (const auto &[name, descr] : joint_command_interfaces_) {
    set_command(name, 0.0);
  }

  RCLCPP_INFO(get_logger(), "Successfully configured!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
VescHardware::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Activating VESC hardware interface...");

  // Create VESC interface and setup callbacks
  try {
    vesc_interface_ = std::make_unique<vesc_driver::VescInterface>();

    // Setup packet and error handlers
    vesc_interface_->setPacketHandler(std::bind(
        &VescHardware::vescPacketCallback, this, std::placeholders::_1));
    vesc_interface_->setErrorHandler(std::bind(&VescHardware::vescErrorCallback,
                                               this, std::placeholders::_1));

    // Connect to VESC
    vesc_interface_->connect(device_);
    RCLCPP_INFO(get_logger(), "Connected to VESC on %s", device_.c_str());

    // Request firmware version
    vesc_interface_->requestFWVersion();
  } catch (const vesc_driver::SerialException & e) {
    RCLCPP_FATAL(get_logger(), "Failed to connect to VESC: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  polled_once_ = false;

  RCLCPP_INFO(get_logger(), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn VescHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating VESC hardware interface...");

  claimed_command_interfaces_.clear();

  // Disconnect and destroy VESC interface
  if (vesc_interface_) {
    vesc_interface_->disconnect();
    vesc_interface_.reset();
    RCLCPP_INFO(get_logger(), "Disconnected from VESC");
  }

  RCLCPP_INFO(get_logger(), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type
VescHardware::read(
  const rclcpp::Time & time,
  const rclcpp::Duration & /*period*/)
{
  // Poll the VESC at its own rate instead of once per control cycle: the serial
  // link cannot carry telemetry traffic at the control loop rate.
  if (vesc_interface_ &&
    (!polled_once_ || (time - last_poll_time_).seconds() >= 1.0 / polling_frequency_))
  {
    polled_once_ = true;
    last_poll_time_ = time;
    vesc_interface_->requestState();
    if (!sensor_state_interfaces_.empty()) {
      vesc_interface_->requestImuData();
    }
  }

  // Best-effort refresh from the background thread's latest snapshot; keep the
  // previous cycle's values if the box could not be locked.
  if (auto latest = hw_state_box_.try_get()) {
    hw_state_rt_ = *latest;
  }

  // Update state interfaces with current values from hw_state_rt_
  for (const auto &[name, descr] : joint_state_interfaces_) {
    std::string interface_type = name.substr(name.find_last_of("/") + 1);
    auto it = state_interfaces_.find(interface_type);
    if (it != state_interfaces_.end() && it->second.get_value) {
      set_state(name, it->second.get_value());
    }
  }
  for (const auto &[name, descr] : sensor_state_interfaces_) {
    std::string interface_type = name.substr(name.find_last_of("/") + 1);
    auto it = state_interfaces_.find(interface_type);
    if (it != state_interfaces_.end() && it->second.get_value) {
      set_state(name, it->second.get_value());
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
VescHardware::write(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & /*period*/)
{
  if (!vesc_interface_) {
    return hardware_interface::return_type::ERROR;
  }

  // Only drive interfaces claimed by a controller, so no controller switch
  // leaves the VESC following a default or stale target.
  for (const auto &[name, descr] : joint_command_interfaces_) {
    if (claimed_command_interfaces_.count(name) == 0) {
      continue;
    }
    // Extract interface type from full name "motor_joint/velocity"
    std::string interface_type = name.substr(name.find_last_of("/") + 1);
    auto it = command_interfaces_.find(interface_type);
    if (it != command_interfaces_.end() && it->second.set_command) {
      it->second.set_command(get_command(name));
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type VescHardware::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  for (const auto & name : start_interfaces) {
    claimed_command_interfaces_.insert(name);
  }
  for (const auto & name : stop_interfaces) {
    claimed_command_interfaces_.erase(name);
  }
  return hardware_interface::return_type::OK;
}

double VescHardware::convertDegToMechanicalRad(double vesc_position_deg) const
{
  const double position_rad = vesc_position_deg * M_PI / 180.0;
  return position_rad / gear_ratio_;
}

double
VescHardware::convertMechanicalRadToDeg(double mechanical_position_rad) const
{
  const double motor_position_rad = mechanical_position_rad * gear_ratio_;
  return motor_position_rad * 180.0 / M_PI;
}

double VescHardware::convertERPMtoMechanicalRadSec(double vesc_erpm) const
{
  const double motor_rpm = vesc_erpm / static_cast<double>(pole_pairs_);
  const double motor_rad_s = motor_rpm * (2.0 * M_PI / 60.0);
  return motor_rad_s / gear_ratio_;
}

double VescHardware::convertMechanicalRadSecToERPM(
  double mechanical_velocity_rad_s) const
{
  const double output_rpm = mechanical_velocity_rad_s * 60.0 / (2.0 * M_PI);
  const double motor_rpm = output_rpm * gear_ratio_;
  const double erpm = motor_rpm * static_cast<double>(pole_pairs_);
  return erpm;
}

void VescHardware::populate_state_definitions()
{
  // servo state interface
  state_interfaces_[CUSTOM_HW_IF_SERVO] = {
    false,
    [this]() {return hw_command_servo_;},
    ComponentType::JOINT,
    ComponentGroup::SERVO
  };

  // Motor current state interfaces
  state_interfaces_[hardware_interface::HW_IF_POSITION] = {
    false,
    [this]() {return hw_state_rt_.position;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };
  state_interfaces_[hardware_interface::HW_IF_VELOCITY] = {
    false,
    [this]() {return hw_state_rt_.velocity;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };
  state_interfaces_[CUSTOM_HW_IF_AVG_ID] = {
    false,
    [this]() {return hw_state_rt_.avg_id;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };
  state_interfaces_[CUSTOM_HW_IF_AVG_IQ] = {
    false,
    [this]() {return hw_state_rt_.avg_iq;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };
  state_interfaces_[CUSTOM_HW_IF_AVG_VD] = {
    false,
    [this]() {return hw_state_rt_.avg_vd;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };
  state_interfaces_[CUSTOM_HW_IF_AVG_VQ] = {
    false,
    [this]() {return hw_state_rt_.avg_vq;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };
  state_interfaces_[CUSTOM_HW_IF_DUTY_CYCLE] = {
    false,
    [this]() {return hw_state_rt_.duty_cycle;},
    ComponentType::JOINT,
    ComponentGroup::ROTOR
  };

  // IMU state interfaces - Quaternion orientation
  state_interfaces_[CUSTOM_HW_IF_ORIENTATION_X] = {
    false,
    [this]() {return hw_state_rt_.imu_orientation_x;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_ORIENTATION_Y] = {
    false,
    [this]() {return hw_state_rt_.imu_orientation_y;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_ORIENTATION_Z] = {
    false,
    [this]() {return hw_state_rt_.imu_orientation_z;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_ORIENTATION_W] = {
    false,
    [this]() {return hw_state_rt_.imu_orientation_w;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };

  // IMU state interfaces - Euler angles
  state_interfaces_[CUSTOM_HW_IF_ROLL] = {
    false,
    [this]() {return hw_state_rt_.imu_roll;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_PITCH] = {
    false,
    [this]() {return hw_state_rt_.imu_pitch;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_YAW] = {
    false,
    [this]() {return hw_state_rt_.imu_yaw;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };

  // IMU state interfaces - Angular velocity
  state_interfaces_[CUSTOM_HW_IF_ANGULAR_VELOCITY_X] = {
    false,
    [this]() {return hw_state_rt_.imu_angular_velocity_x;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_ANGULAR_VELOCITY_Y] = {
    false,
    [this]() {return hw_state_rt_.imu_angular_velocity_y;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_ANGULAR_VELOCITY_Z] = {
    false,
    [this]() {return hw_state_rt_.imu_angular_velocity_z;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };

  // IMU state interfaces - Linear acceleration
  state_interfaces_[CUSTOM_HW_IF_LINEAR_ACCELERATION_X] = {
    false,
    [this]() {return hw_state_rt_.imu_linear_acceleration_x;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_LINEAR_ACCELERATION_Y] = {
    false,
    [this]() {return hw_state_rt_.imu_linear_acceleration_y;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_LINEAR_ACCELERATION_Z] = {
    false,
    [this]() {return hw_state_rt_.imu_linear_acceleration_z;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };

  // IMU state interfaces - Magnetic field
  state_interfaces_[CUSTOM_HW_IF_MAGNETIC_FIELD_X] = {
    false,
    [this]() {return hw_state_rt_.imu_magnetic_field_x;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_MAGNETIC_FIELD_Y] = {
    false,
    [this]() {return hw_state_rt_.imu_magnetic_field_y;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
  state_interfaces_[CUSTOM_HW_IF_MAGNETIC_FIELD_Z] = {
    false,
    [this]() {return hw_state_rt_.imu_magnetic_field_z;},
    ComponentType::SENSOR,
    ComponentGroup::IMU
  };
}

hardware_interface::CallbackReturn VescHardware::validate_and_mark_requested_state_interfaces(
  const hardware_interface::ComponentInfo & component)
{
  for (const auto & state_interface : component.state_interfaces) {
    auto it = state_interfaces_.find(state_interface.name);
    if (it == state_interfaces_.end()) {
      RCLCPP_FATAL(
        get_logger(),
        "Unsupported state interface '%s' requested for component '%s'. Use individual "
        "interface names such as 'orientation.x', not group names.",
        state_interface.name.c_str(), component.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (it->second.requested) {
      RCLCPP_FATAL(
        get_logger(),
        "Duplicate state interface '%s' requested for component '%s'",
        state_interface.name.c_str(), component.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    it->second.requested = true;
    RCLCPP_INFO(
      get_logger(), "State interface '%s' requested", state_interface.name.c_str());
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn VescHardware::validate_and_mark_requested_command_interfaces(
  const hardware_interface::ComponentInfo & component)
{
  // Check which command interfaces are requested
  for (const auto & command_interface : component.command_interfaces) {
    // check that it's a valid interface name
    auto it = command_interfaces_.find(command_interface.name);
    if (it == command_interfaces_.end()) {
      RCLCPP_FATAL(
          get_logger(),
          "Unsupported command interface '%s' requested for component '%s'",
          command_interface.name.c_str(), component.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    // check that it was not previously requested
    if (it->second.requested) {
      RCLCPP_FATAL(
          get_logger(),
          "Duplicate command interface '%s' requested for component '%s'",
          command_interface.name.c_str(), component.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    it->second.requested = true;
    RCLCPP_INFO(get_logger(), "Command interface '%s' requested",
                command_interface.name.c_str());
  }

  // A single VESC can only be commanded in one control mode at a time.
  if (component.command_interfaces.size() > 1) {
    RCLCPP_FATAL(
        get_logger(),
        "Component '%s' requests more than one command interface, but only a "
        "single control mode can be active at a time.",
        component.name.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn VescHardware::validate_status_and_command_mix(
  const hardware_interface::ComponentInfo & component, ComponentType type)
{
  std::set<ComponentGroup> groups_seen;
  std::set<ComponentType> types_seen;

  // enumerate the types and groups of both state and command interface.
  // Ensure there is only a single type and is equal to the expected type,
  // and that there is only a single group.
  for (const auto & state_interface : component.state_interfaces) {
    auto it = state_interfaces_.find(state_interface.name);
    if (it != state_interfaces_.end()) {
      groups_seen.insert(it->second.component_group);
      types_seen.insert(it->second.component_type);
    }
  }
  for (const auto & command_interface : component.command_interfaces) {
    auto it = command_interfaces_.find(command_interface.name);
    if (it != command_interfaces_.end()) {
      groups_seen.insert(it->second.component_group);
      types_seen.insert(it->second.component_type);
    }
  }
  if (groups_seen.size() > 1) {
    std::string groups_list;
    for (const auto & group : groups_seen) {
      if (!groups_list.empty()) {
        groups_list += ", ";
      }
      groups_list += component_group_to_string(group);
    }
    RCLCPP_FATAL(
        get_logger(),
        "Component '%s' requests interfaces from different, mutually exclusive "
        "control groups [%s]. All interfaces of a component must belong to the "
        "same group.",
        component.name.c_str(), groups_list.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // A component that requested no interfaces has nothing to check, and
  // types_seen.begin() must not be dereferenced in that case.
  if (types_seen.empty()) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  // The component must request interfaces of exactly one type, and that type
  // must match the tag the component was declared under. The size check also
  // guards the invariant that each control group maps to a single type.
  if (types_seen.size() > 1 || *types_seen.begin() != type) {
    std::string types_list;
    for (const auto & seen_type : types_seen) {
      if (!types_list.empty()) {
        types_list += ", ";
      }
      types_list += component_type_to_string(seen_type);
    }
    RCLCPP_FATAL(
        get_logger(),
        "Component '%s' is declared as %s but requests interfaces of type [%s]. "
        "A component's declared type must match the type of its interfaces.",
        component.name.c_str(), component_type_to_string(type),
        types_list.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

void VescHardware::populate_command_definitions()
{
  // Servo command interface
  command_interfaces_[CUSTOM_HW_IF_SERVO] = {
    false,
    [this](double value) {
      hw_command_servo_ = value;
      vesc_interface_->setServo(hw_command_servo_);
    },
    ComponentType::JOINT,
    ComponentGroup::SERVO,
  };

  // Motor command interfaces
  command_interfaces_[hardware_interface::HW_IF_POSITION] = {
    false,
    [this](double value) {
      double vesc_position = convertMechanicalRadToDeg(value);
      vesc_interface_->setPosition(vesc_position);
    },
    ComponentType::JOINT,
    ComponentGroup::ROTOR,
  };
  command_interfaces_[hardware_interface::HW_IF_VELOCITY] = {
    false,
    [this](double value) {
      double vesc_erpm = convertMechanicalRadSecToERPM(value);
      vesc_interface_->setSpeed(vesc_erpm);
    },
    ComponentType::JOINT,
    ComponentGroup::ROTOR,
  };
  command_interfaces_[CUSTOM_HW_IF_DUTY_CYCLE] = {
    false,
    [this](double value) {
      // Clamp duty cycle to [0, 1] range
      double clamped_duty_cycle = std::clamp(value, 0.0, 1.0);
      vesc_interface_->setDutyCycle(clamped_duty_cycle);
    },
    ComponentType::JOINT,
    ComponentGroup::ROTOR,
  };
  command_interfaces_[hardware_interface::HW_IF_CURRENT] = {
    false,
    [this](double value) {
      vesc_interface_->setCurrent(value);
    },
    ComponentType::JOINT,
    ComponentGroup::ROTOR,
  };
  command_interfaces_[CUSTOM_HW_IF_BRAKE] = {
    false,
    [this](double value) {
      vesc_interface_->setBrake(value);
    },
    ComponentType::JOINT,
    ComponentGroup::ROTOR,
  };
}

void VescHardware::processValuesPacket(
  const vesc_driver::VescPacketValues *values_packet)
{
  if (!values_packet) {
    return;
  }

  // Only this (background) thread touches hw_state_bg_, so plain field writes
  // are safe here; the RT thread only ever sees it via hw_state_box_.
  hw_state_bg_.position = convertDegToMechanicalRad(values_packet->pid_pos_now());
  hw_state_bg_.velocity = convertERPMtoMechanicalRadSec(values_packet->rpm());
  hw_state_bg_.avg_id = values_packet->avg_id();
  hw_state_bg_.avg_iq = values_packet->avg_iq();
  hw_state_bg_.avg_vd = values_packet->avg_vd();
  hw_state_bg_.avg_vq = values_packet->avg_vq();
  hw_state_bg_.duty_cycle = values_packet->duty_cycle_now();

  hw_state_box_.set(hw_state_bg_);

  publishVescState(*values_packet);
}

void VescHardware::processImuPacket(
  const vesc_driver::VescPacketImu *imu_packet)
{
  if (!imu_packet) {
    return;
  }

  auto deg_to_rad = [](double deg) {return deg * M_PI / 180.0;};

  constexpr double STANDARD_GRAVITY = 9.80665;

  // Only this (background) thread touches hw_state_bg_, so plain field writes
  // are safe here; the RT thread only ever sees it via hw_state_box_.
  hw_state_bg_.imu_orientation_x = imu_packet->q_x();
  hw_state_bg_.imu_orientation_y = imu_packet->q_y();
  hw_state_bg_.imu_orientation_z = imu_packet->q_z();
  hw_state_bg_.imu_orientation_w = imu_packet->q_w();

  hw_state_bg_.imu_roll = deg_to_rad(imu_packet->roll());
  hw_state_bg_.imu_pitch = deg_to_rad(imu_packet->pitch());
  hw_state_bg_.imu_yaw = deg_to_rad(imu_packet->yaw());

  // Store angular velocity (convert from degrees/second to radians/second)
  hw_state_bg_.imu_angular_velocity_x = deg_to_rad(imu_packet->gyr_x());
  hw_state_bg_.imu_angular_velocity_y = deg_to_rad(imu_packet->gyr_y());
  hw_state_bg_.imu_angular_velocity_z = deg_to_rad(imu_packet->gyr_z());

  // Store linear acceleration (convert from 'g' to m/s²)
  hw_state_bg_.imu_linear_acceleration_x = imu_packet->acc_x() * STANDARD_GRAVITY;
  hw_state_bg_.imu_linear_acceleration_y = imu_packet->acc_y() * STANDARD_GRAVITY;
  hw_state_bg_.imu_linear_acceleration_z = imu_packet->acc_z() * STANDARD_GRAVITY;

  // Store magnetic field (in raw units as received)
  hw_state_bg_.imu_magnetic_field_x = imu_packet->mag_x();
  hw_state_bg_.imu_magnetic_field_y = imu_packet->mag_y();
  hw_state_bg_.imu_magnetic_field_z = imu_packet->mag_z();

  hw_state_box_.set(hw_state_bg_);

  publishVescImu(*imu_packet);
}

void VescHardware::publishVescImu(
  const vesc_driver::VescPacketImu & imu_packet)
{
  if (!realtime_imu_publisher_) {
    return;
  }

  if (realtime_imu_publisher_->trylock()) {
    auto & msg = realtime_imu_publisher_->msg_;

    msg.header.stamp = get_node()->now();
    msg.header.frame_id = "";

    // Euler angles (in degrees as received)
    msg.imu.ypr.x = imu_packet.yaw();
    msg.imu.ypr.y = imu_packet.pitch();
    msg.imu.ypr.z = imu_packet.roll();

    // Linear acceleration (in g's as received)
    msg.imu.linear_acceleration.x = imu_packet.acc_x();
    msg.imu.linear_acceleration.y = imu_packet.acc_y();
    msg.imu.linear_acceleration.z = imu_packet.acc_z();

    // Angular velocity (in degrees/second as received)
    msg.imu.angular_velocity.x = imu_packet.gyr_x();
    msg.imu.angular_velocity.y = imu_packet.gyr_y();
    msg.imu.angular_velocity.z = imu_packet.gyr_z();

    // Compass (in raw units as received)
    msg.imu.compass.x = imu_packet.mag_x();
    msg.imu.compass.y = imu_packet.mag_y();
    msg.imu.compass.z = imu_packet.mag_z();

    // Orientation quaternion
    msg.imu.orientation.w = imu_packet.q_w();
    msg.imu.orientation.x = imu_packet.q_x();
    msg.imu.orientation.y = imu_packet.q_y();
    msg.imu.orientation.z = imu_packet.q_z();

    realtime_imu_publisher_->unlockAndPublish();
  }
}

void VescHardware::publishVescState(
  const vesc_driver::VescPacketValues & values_packet)
{
  if (!realtime_hardware_values_publisher_) {
    return;
  }

  if (realtime_hardware_values_publisher_->trylock()) {
    auto & msg = realtime_hardware_values_publisher_->msg_;

    // Temperature measurements
    msg.temp_fet = values_packet.temp_fet();
    msg.temp_motor = values_packet.temp_motor();
    msg.ntc_temp_mos1 = values_packet.temp_mos1();
    msg.ntc_temp_mos2 = values_packet.temp_mos2();
    msg.ntc_temp_mos3 = values_packet.temp_mos3();

    // Current measurements
    msg.current_motor = values_packet.avg_motor_current();
    msg.current_input = values_packet.avg_input_current();
    msg.avg_id = values_packet.avg_id();
    msg.avg_iq = values_packet.avg_iq();

    // Voltage measurements
    msg.voltage_input = values_packet.v_in();
    msg.avg_vd = values_packet.avg_vd();
    msg.avg_vq = values_packet.avg_vq();

    // Duty cycle and speed
    msg.duty_cycle = values_packet.duty_cycle_now();
    msg.speed = values_packet.rpm();

    // Energy and charge tracking
    msg.charge_drawn = values_packet.amp_hours();
    msg.charge_regen = values_packet.amp_hours_charged();
    msg.energy_drawn = values_packet.watt_hours();
    msg.energy_regen = values_packet.watt_hours_charged();

    // Position and distance tracking
    msg.displacement = values_packet.tachometer();
    msg.distance_traveled = values_packet.tachometer_abs();
    msg.pid_pos_now = values_packet.pid_pos_now();

    // Status
    msg.fault_code = values_packet.fault_code();
    msg.controller_id = values_packet.controller_id();

    realtime_hardware_values_publisher_->unlockAndPublish();
  }
}

void VescHardware::vescPacketCallback(
  const vesc_driver::VescPacketConstPtr & packet)
{
  if (!packet) {
    RCLCPP_WARN(rclcpp::get_logger("VescHardware"), "vescPacketCallback called, but "
                                                       "no packet received");
    return;
  }

  if (packet->name() == "Values") {
    const auto *values_packet =
      dynamic_cast<const vesc_driver::VescPacketValues *>(packet.get());
    processValuesPacket(values_packet);
  } else if (packet->name() == "FWVersion") {
    const auto *fw_packet =
      dynamic_cast<const vesc_driver::VescPacketFWVersion *>(packet.get());
    if (fw_packet) {
      RCLCPP_INFO(
        get_logger(),
        "VESC Firmware Version: %d.%d, Hardware: %s, Paired: %s",
        fw_packet->fwMajor(),
        fw_packet->fwMinor(),
        fw_packet->hwname().c_str(),
        fw_packet->paired() ? "yes" : "no"
      );
    }
  } else if (packet->name() == "ImuData") {
    const auto *imu_packet =
      dynamic_cast<const vesc_driver::VescPacketImu *>(packet.get());
    processImuPacket(imu_packet);
  }
}

void VescHardware::vescErrorCallback(const std::string & error)
{
  RCLCPP_ERROR(get_logger(), "VESC error: %s", error.c_str());
}

const char * VescHardware::component_group_to_string(ComponentGroup group) const
{
  switch (group) {
    case vesc_hardware::VescHardware::ComponentGroup::ROTOR:
      return "ROTOR";
    case vesc_hardware::VescHardware::ComponentGroup::SERVO:
      return "SERVO";
    case vesc_hardware::VescHardware::ComponentGroup::IMU:
      return "IMU";
  }
  return "UNKNOWN";
}

const char * VescHardware::component_type_to_string(ComponentType type) const
{
  switch (type) {
    case vesc_hardware::VescHardware::ComponentType::JOINT:
      return "JOINT";
    case vesc_hardware::VescHardware::ComponentType::SENSOR:
      return "SENSOR";
  }
  return "UNKNOWN";
}

}  // namespace vesc_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(vesc_hardware::VescHardware,
                       hardware_interface::SystemInterface)

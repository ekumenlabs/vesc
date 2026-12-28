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

#ifndef VESC_HARDWARE__VESC_HARDWARE_HPP_
#define VESC_HARDWARE__VESC_HARDWARE_HPP_

#include <functional>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>
#include <unordered_map>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "vesc_driver/vesc_interface.hpp"
#include "vesc_msgs/msg/vesc_imu_stamped.hpp"
#include "vesc_msgs/msg/vesc_state.hpp"

namespace vesc_hardware
{
class VescHardware : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(VescHardware)

  /**
   * \brief Initialization of the hardware interface from data parsed from the
   * robot's URDF. \param params Hardware component interface parameters
   * containing executor and HardwareInfo. \return CallbackReturn::SUCCESS if
   * initialization was successful, CallbackReturn::ERROR otherwise.
   *
   * This method is called once during the initialization phase. It should:
   * - Initialize all member variables
   * - Process parameters from the HardwareInfo structure
   * - Validate that all required parameters are present and valid
   */
  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
  override;

  /**
   * \brief Configuration of the hardware interface.
   * \param previous_state The previous lifecycle state.
   * \return CallbackReturn::SUCCESS if configuration was successful,
   * CallbackReturn::ERROR otherwise.
   *
   * This method is called when the hardware component is configured. It should:
   * - Setup communication to the hardware
   * - Prepare everything so that the hardware can be activated
   * - Allocate resources needed for communication
   */
  hardware_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * \brief Activation of the hardware interface.
   * \param previous_state The previous lifecycle state.
   * \return CallbackReturn::SUCCESS if activation was successful,
   * CallbackReturn::ERROR otherwise.
   *
   * This method is called when the hardware component is activated. It should:
   * - Enable hardware "power"
   * - Start any background processes needed for operation
   * - Prepare the hardware to accept commands
   */
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * \brief Deactivation of the hardware interface.
   * \param previous_state The previous lifecycle state.
   * \return CallbackReturn::SUCCESS if deactivation was successful,
   * CallbackReturn::ERROR otherwise.
   *
   * This method is called when the hardware component is deactivated. It
   * should:
   * - Disable hardware "power"
   * - Stop any background processes
   * - Put hardware in a safe state
   */
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  /**
   * \brief Read the current state from the hardware.
   * \param time Current time.
   * \param period Time elapsed since the last read.
   * \return return_type::OK if the read was successful, return_type::ERROR
   * otherwise.
   *
   * This method is called periodically to get the states from the hardware and
   * store them to internal variables that were defined in
   * export_state_interfaces. This method must be real-time safe.
   */
  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  /**
   * \brief Write commands to the hardware.
   * \param time Current time.
   * \param period Time elapsed since the last write.
   * \return return_type::OK if the write was successful, return_type::ERROR
   * otherwise.
   *
   * This method is called periodically to command the hardware based on the
   * values stored in internal variables that were defined in
   * export_command_interfaces. This method must be real-time safe.
   */
  hardware_interface::return_type
  write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /**
   * \brief Track the command interfaces claimed by controllers.
   * \param start_interfaces Interfaces being claimed.
   * \param stop_interfaces Interfaces being released.
   * \return return_type::OK.
   *
   * Commands are only sent to the VESC for claimed interfaces, so the hardware
   * does not push default or stale targets between controller switches.
   */
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

private:
  enum class ComponentGroup
  {
    ROTOR,
    SERVO,
    IMU,
  };

  enum class ComponentType
  {
    JOINT,
    SENSOR,
  };

  // VESC callback handlers
  void vescPacketCallback(const vesc_driver::VescPacketConstPtr & packet);
  void vescErrorCallback(const std::string & error);

  // VESC packet processing
  void processValuesPacket(const vesc_driver::VescPacketValues *values_packet);
  void processImuPacket(const vesc_driver::VescPacketImu *imu_packet);
  void publishVescState(const vesc_driver::VescPacketValues & values_packet);
  void publishVescImu(const vesc_driver::VescPacketImu & imu_packet);

  // Conversion functions for VESC values to mechanical values (for reading
  // state)
  double convertDegToMechanicalRad(double vesc_position_deg) const;
  double convertERPMtoMechanicalRadSec(double vesc_erpm) const;

  // Conversion functions for mechanical values to VESC values (for writing
  // commands)
  double convertMechanicalRadToDeg(double mechanical_position_rad) const;
  double convertMechanicalRadSecToERPM(double mechanical_velocity_rad_s) const;

  // Interface definition initialization
  void populate_state_definitions();
  void populate_command_definitions();
  hardware_interface::CallbackReturn validate_and_mark_requested_state_interfaces(
    const hardware_interface::ComponentInfo & component);
  hardware_interface::CallbackReturn validate_and_mark_requested_command_interfaces(
    const hardware_interface::ComponentInfo & component);
  hardware_interface::CallbackReturn validate_status_and_command_mix(
    const hardware_interface::ComponentInfo & component, ComponentType type);

  const char * component_group_to_string(ComponentGroup group) const;
  const char * component_type_to_string(ComponentType type) const;

  // Interface data structures
  struct StateInterfaceData
  {
    bool requested;  // Whether this interface was requested in URDF
    std::function<double()> get_value;  // Functor to retrieve current state value

    ComponentType component_type;  // Control type for this interface
    ComponentGroup component_group;  // Control group for this interface
  };

  struct CommandInterfaceData
  {
    bool requested;  // Whether this interface was requested in URDF
    std::function<void(double)> set_command;  // Functor to send command to hardware

    ComponentType component_type;  // Control type for this interface
    ComponentGroup component_group;  // Control group for this interface
  };

  // Telemetry read from the VESC on the background (packet callback) thread and
  // consumed by the RT thread in read(). Exchanged via hw_state_box_ instead of
  // per-field atomics.
  struct HwStateData
  {
    double position{0.0};
    double velocity{0.0};
    double avg_id{0.0};
    double avg_iq{0.0};
    double avg_vd{0.0};
    double avg_vq{0.0};
    double duty_cycle{0.0};

    double imu_orientation_x{0.0};
    double imu_orientation_y{0.0};
    double imu_orientation_z{0.0};
    double imu_orientation_w{0.0};
    double imu_roll{0.0};
    double imu_pitch{0.0};
    double imu_yaw{0.0};
    double imu_angular_velocity_x{0.0};
    double imu_angular_velocity_y{0.0};
    double imu_angular_velocity_z{0.0};
    double imu_linear_acceleration_x{0.0};
    double imu_linear_acceleration_y{0.0};
    double imu_linear_acceleration_z{0.0};
    double imu_magnetic_field_x{0.0};
    double imu_magnetic_field_y{0.0};
    double imu_magnetic_field_z{0.0};
  };

  // Hardware parameters
  std::string device_;
  double gear_ratio_;  // Gear ratio between motor and output
  int pole_pairs_;  // Motor pole pairs
  bool publish_raw_state_;  // Whether to publish raw VESC telemetry
  double polling_frequency_;  // Telemetry polling rate
  bool polled_once_{true};  // Whether a poll was issued since activation
  rclcpp::Time last_poll_time_;

  // Background (packet callback) thread's copy: written directly from VESC
  // packets, then pushed into hw_state_box_ for the RT thread to pick up.
  HwStateData hw_state_bg_;
  realtime_tools::RealtimeThreadSafeBox<HwStateData> hw_state_box_;
  // RT thread's copy: refreshed from hw_state_box_ at the start of read(), and
  // read directly by the state interface get_value functors.
  HwStateData hw_state_rt_;

  // Command storage (servo only - state mirrors command since VESC can't read it)
  // Only ever touched by the RT thread (write() and read() both run there), so
  // no synchronization is needed.
  double hw_command_servo_;

  // Interface availability tracking
  std::unordered_map<std::string, StateInterfaceData> state_interfaces_;
  std::unordered_map<std::string, CommandInterfaceData> command_interfaces_;
  std::unordered_set<std::string> claimed_command_interfaces_;

  // VESC interface
  std::unique_ptr<vesc_driver::VescInterface> vesc_interface_;

  // Publisher for hardware values
  std::shared_ptr<rclcpp::Publisher<vesc_msgs::msg::VescState>>
  hardware_values_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<vesc_msgs::msg::VescState>>
  realtime_hardware_values_publisher_;

  // Publisher for IMU data
  std::shared_ptr<rclcpp::Publisher<vesc_msgs::msg::VescImuStamped>>
  imu_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<vesc_msgs::msg::VescImuStamped>>
  realtime_imu_publisher_;
};

}  // namespace vesc_hardware

#endif  // VESC_HARDWARE__VESC_HARDWARE_HPP_

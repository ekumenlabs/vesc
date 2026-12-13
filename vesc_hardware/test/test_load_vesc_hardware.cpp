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

#include <gmock/gmock.h>

#include <string>

#include "hardware_interface/resource_manager.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

namespace
{

// Wraps a <ros2_control> block into a complete URDF and reports whether the
// hardware component inside it was successfully initialized.
bool ros2_control_block_loads(const std::string & ros2_control_block)
{
  const std::string urdf = ros2_control_test_assets::urdf_head +
    ros2_control_block + ros2_control_test_assets::urdf_tail;

  hardware_interface::ResourceManager rm(
    urdf, rclcpp::Clock::make_shared(), rclcpp::get_logger("test_vesc_hardware"));
  return rm.are_components_initialized();
}

constexpr char kHardwareBlock[] =
  "  <hardware>\n"
  "    <plugin>vesc_hardware/VescHardware</plugin>\n"
  "    <param name=\"device\">/dev/ttyUSB99</param>\n"
  "  </hardware>\n";

}  // namespace

TEST(TestVescHardware, valid_joint_is_initialized)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"velocity\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_TRUE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, valid_joint_and_imu_sensor_is_initialized)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"velocity\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "      <state_interface name=\"orientation.y\"/>\n"
    "      <state_interface name=\"orientation.z\"/>\n"
    "      <state_interface name=\"orientation.w\"/>\n"
    "      <state_interface name=\"angular_velocity.x\"/>\n"
    "      <state_interface name=\"angular_velocity.y\"/>\n"
    "      <state_interface name=\"angular_velocity.z\"/>\n"
    "      <state_interface name=\"linear_acceleration.x\"/>\n"
    "      <state_interface name=\"linear_acceleration.y\"/>\n"
    "      <state_interface name=\"linear_acceleration.z\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_TRUE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, valid_motor_servo_and_imu_configuration_is_initialized)
{
  // A motor joint, a servo joint, and an IMU sensor can coexist.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"velocity\"/>\n"
    "      <state_interface name=\"average_id\"/>\n"
    "      <state_interface name=\"average_iq\"/>\n"
    "      <state_interface name=\"average_vd\"/>\n"
    "      <state_interface name=\"average_vq\"/>\n"
    "      <state_interface name=\"duty_cycle\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "    <joint name=\"joint2\">\n"
    "      <state_interface name=\"servo\"/>\n"
    "      <command_interface name=\"servo\"/>\n"
    "    </joint>\n"
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "      <state_interface name=\"orientation.y\"/>\n"
    "      <state_interface name=\"orientation.z\"/>\n"
    "      <state_interface name=\"orientation.w\"/>\n"
    "      <state_interface name=\"euler_angles.roll\"/>\n"
    "      <state_interface name=\"euler_angles.pitch\"/>\n"
    "      <state_interface name=\"euler_angles.yaw\"/>\n"
    "      <state_interface name=\"angular_velocity.x\"/>\n"
    "      <state_interface name=\"angular_velocity.y\"/>\n"
    "      <state_interface name=\"angular_velocity.z\"/>\n"
    "      <state_interface name=\"linear_acceleration.x\"/>\n"
    "      <state_interface name=\"linear_acceleration.y\"/>\n"
    "      <state_interface name=\"linear_acceleration.z\"/>\n"
    "      <state_interface name=\"magnetic_field.x\"/>\n"
    "      <state_interface name=\"magnetic_field.y\"/>\n"
    "      <state_interface name=\"magnetic_field.z\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_TRUE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, missing_device_parameter_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n"
    "    <hardware>\n"
    "      <plugin>vesc_hardware/VescHardware</plugin>\n"
    "    </hardware>\n"
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, unknown_joint_state_interface_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"bogus\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, unknown_joint_command_interface_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <command_interface name=\"bogus\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, duplicate_joint_state_interface_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"position\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, duplicate_joint_command_interface_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, multiple_command_interfaces_fail)
{
  // A single VESC can only be commanded in one control mode at a time.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"velocity\"/>\n"
    "      <command_interface name=\"position\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, mixed_control_groups_on_joint_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"servo\"/>\n"
    "      <command_interface name=\"velocity\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, mixed_servo_and_motor_joint_fails)
{
  // A single joint cannot mix the servo and motor (rotor) control groups.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <joint name=\"joint1\">\n"
    "      <state_interface name=\"position\"/>\n"
    "      <state_interface name=\"velocity\"/>\n"
    "      <command_interface name=\"servo\"/>\n"
    "    </joint>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, sensor_with_joint_interface_fails)
{
  // A sensor can only request sensor (IMU) interfaces; requesting a joint
  // interface such as 'position' must be rejected by the type check.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"position\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, unknown_sensor_state_interface_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"bogus\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, valid_imu_sensor_is_initialized)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "      <state_interface name=\"orientation.y\"/>\n"
    "      <state_interface name=\"orientation.z\"/>\n"
    "      <state_interface name=\"orientation.w\"/>\n"
    "      <state_interface name=\"euler_angles.roll\"/>\n"
    "      <state_interface name=\"euler_angles.pitch\"/>\n"
    "      <state_interface name=\"euler_angles.yaw\"/>\n"
    "      <state_interface name=\"angular_velocity.x\"/>\n"
    "      <state_interface name=\"angular_velocity.y\"/>\n"
    "      <state_interface name=\"angular_velocity.z\"/>\n"
    "      <state_interface name=\"linear_acceleration.x\"/>\n"
    "      <state_interface name=\"linear_acceleration.y\"/>\n"
    "      <state_interface name=\"linear_acceleration.z\"/>\n"
    "      <state_interface name=\"magnetic_field.x\"/>\n"
    "      <state_interface name=\"magnetic_field.y\"/>\n"
    "      <state_interface name=\"magnetic_field.z\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_TRUE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, duplicate_imu_state_interface_fails)
{
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "      <state_interface name=\"orientation.y\"/>\n"
    "      <state_interface name=\"orientation.z\"/>\n"
    "      <state_interface name=\"orientation.w\"/>\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "      <state_interface name=\"orientation.y\"/>\n"
    "      <state_interface name=\"orientation.z\"/>\n"
    "      <state_interface name=\"orientation.w\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, sensor_mixing_joint_and_imu_interfaces_fails)
{
  // IMU sensors may only request sensor (IMU) interfaces; mixing in a joint
  // interface such as 'position' must be rejected by the type check.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "      <state_interface name=\"orientation.y\"/>\n"
    "      <state_interface name=\"orientation.z\"/>\n"
    "      <state_interface name=\"orientation.w\"/>\n"
    "      <state_interface name=\"position\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, individual_imu_interface_is_initialized)
{
  // IMU interfaces have to be requested individually.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation.x\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_TRUE(ros2_control_block_loads(ros2_control_block));
}

TEST(TestVescHardware, group_imu_interface_fails)
{
  // Group names, such as 'orientation', are not exported by the framework, so
  // the individual interfaces have to be requested instead.
  const std::string ros2_control_block =
    "  <ros2_control name=\"VescHardware\" type=\"system\">\n" +
    std::string(kHardwareBlock) +
    "    <sensor name=\"vesc_imu\">\n"
    "      <state_interface name=\"orientation\"/>\n"
    "    </sensor>\n"
    "  </ros2_control>\n";

  EXPECT_FALSE(ros2_control_block_loads(ros2_control_block));
}

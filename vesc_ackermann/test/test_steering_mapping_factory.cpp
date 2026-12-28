// Copyright 2026 VESC contributors
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright
//     notice, this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright
//     notice, this list of conditions and the following disclaimer in the
//     documentation and/or other materials provided with the distribution.
//
//   * Neither the name of the VESC contributors nor the names of its
//     contributors may be used to endorse or promote products derived from
//     this software without specific prior written permission.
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

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "vesc_ackermann/steering_mapping_factory.hpp"

namespace vesc_ackermann
{

class SteeringMappingFactoryTest : public testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(SteeringMappingFactoryTest, DefaultsToExistingLinearCalibration)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("steering_angle_to_servo_gain", -2.0);
  options.append_parameter_override("steering_angle_to_servo_offset", 0.5);
  rclcpp::Node node("linear_test", options);
  const auto mapping = makeSteeringMapping(node);
  EXPECT_DOUBLE_EQ(mapping->steering2servo(0.125), 0.25);
  EXPECT_DOUBLE_EQ(mapping->servo2steering(0.75), -0.125);
}

TEST_F(SteeringMappingFactoryTest, LoadsPiecewiseCalibrationWithoutLinearParameters)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("steering_mapping_method", "piecewise_linear");
  options.append_parameter_override(
    "steering_mapping_servo_positions", std::vector<double>{0.25, 0.5, 0.75});
  options.append_parameter_override("steering_mapping_angles",
      std::vector<double>{0.5, 0.0, -0.25});
  rclcpp::Node node("piecewise_test", options);
  const auto mapping = makeSteeringMapping(node);
  EXPECT_DOUBLE_EQ(mapping->steering2servo(0.25), 0.375);
  EXPECT_DOUBLE_EQ(mapping->servo2steering(0.625), -0.125);
}

TEST_F(SteeringMappingFactoryTest, RejectsUnknownMethod)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("steering_mapping_method", "unknown");
  rclcpp::Node node("invalid_method_test", options);
  EXPECT_THROW(makeSteeringMapping(node), SteeringMappingError);
}

TEST_F(SteeringMappingFactoryTest, ReportsInvalidCalibrationWithoutShuttingDownContext)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("steering_mapping_method", "piecewise_linear");
  options.append_parameter_override(
    "steering_mapping_servo_positions", std::vector<double>{0.25, 0.5});
  options.append_parameter_override("steering_mapping_angles", std::vector<double>{0.1, 0.1});
  rclcpp::Node node("invalid_calibration_test", options);
  try {
    makeSteeringMapping(node);
    FAIL() << "Expected duplicate angles to fail initialization";
  } catch (const SteeringMappingError & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("piecewise_linear"), std::string::npos);
    EXPECT_NE(message.find("strictly monotonic"), std::string::npos);
  }
  EXPECT_TRUE(rclcpp::ok());
}

TEST_F(SteeringMappingFactoryTest, RejectsMissingCalibration)
{
  rclcpp::Node node("missing_calibration_test");
  EXPECT_THROW(makeSteeringMapping(node), SteeringMappingError);
}

}  // namespace vesc_ackermann

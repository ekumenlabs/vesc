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

#ifndef VESC_ACKERMANN__STEERING_MAPPING_FACTORY_HPP_
#define VESC_ACKERMANN__STEERING_MAPPING_FACTORY_HPP_

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "vesc_ackermann/linear_steering_mapping.hpp"
#include "vesc_ackermann/piecewise_linear_steering_mapping.hpp"
#include "vesc_ackermann/steering_mapping_interface.hpp"

namespace vesc_ackermann
{

/// A steering configuration error already reported through the node's logger.
class SteeringMappingError : public rclcpp::exceptions::InvalidParameterValueException
{
public:
  explicit SteeringMappingError(const std::string & message)
  : rclcpp::exceptions::InvalidParameterValueException(message) {}
};

/// Declare the selected method's calibration parameters and build the mapping at startup.
/// @throws SteeringMappingError If the method or its calibration is invalid.
inline std::unique_ptr<SteeringMappingInterface> makeSteeringMapping(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  descriptor.additional_constraints = "Allowed values: linear, piecewise_linear";
  std::string method;
  const auto failure = [&](const std::string & reason) {
      const auto message = "Failed to initialize steering mapping '" + method + "': " + reason;
      RCLCPP_FATAL(node.get_logger(), "%s", message.c_str());
      return SteeringMappingError(message);
    };
  try {
    method = node.declare_parameter<std::string>("steering_mapping_method", "linear", descriptor);
    if (method == "linear") {
      return std::make_unique<LinearSteeringMapping>(
        node.declare_parameter<double>("steering_angle_to_servo_gain"),
        node.declare_parameter<double>("steering_angle_to_servo_offset"));
    }
    if (method == "piecewise_linear") {
      return std::make_unique<PiecewiseLinearSteeringMapping>(
        node.declare_parameter<std::vector<double>>("steering_mapping_servo_positions"),
        node.declare_parameter<std::vector<double>>("steering_mapping_angles"));
    }
  } catch (const std::invalid_argument & error) {
    throw failure(error.what());
  } catch (const rclcpp::exceptions::InvalidParameterTypeException & error) {
    throw failure(error.what());
  } catch (const rclcpp::exceptions::UninitializedStaticallyTypedParameterException & error) {
    throw failure(error.what());
  }
  throw failure("Invalid steering_mapping_method. " + descriptor.additional_constraints);
}

}  // namespace vesc_ackermann

#endif  // VESC_ACKERMANN__STEERING_MAPPING_FACTORY_HPP_

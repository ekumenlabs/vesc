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

#ifndef RUN_NODE_HPP_
#define RUN_NODE_HPP_

#include <cstdlib>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>

#include "vesc_ackermann/steering_mapping_factory.hpp"

namespace vesc_ackermann
{

/// Only the standalone executable owns the ROS context, never a component constructor.
template<typename Node>
int runNode(int argc, char ** argv, const char * logger_name)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<Node> node;
  try {
    node = std::make_shared<Node>(rclcpp::NodeOptions{});
  } catch (const SteeringMappingError &) {
    rclcpp::shutdown();
    return EXIT_FAILURE;
  } catch (const std::runtime_error & error) {
    RCLCPP_FATAL(rclcpp::get_logger(logger_name), "Node initialization failed: %s", error.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}

}  // namespace vesc_ackermann

#endif  // RUN_NODE_HPP_

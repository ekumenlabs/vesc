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

#ifndef VESC_ACKERMANN__STEERING_MAPPING_INTERFACE_HPP_
#define VESC_ACKERMANN__STEERING_MAPPING_INTERFACE_HPP_

namespace vesc_ackermann
{

/// Converts between normalized VESC servo commands and Ackermann steering angles.
/// Zero radians means straight ahead; positive angles steer left.
class SteeringMappingInterface
{
public:
  virtual ~SteeringMappingInterface() = default;

  /// Estimate the steering angle corresponding to a servo command.
  /// @param servo Normalized servo position, nominally in [0, 1].
  /// @return Steering angle in radians. Its range depends on the vehicle calibration.
  virtual double servo2steering(double servo) const = 0;

  /// Compute the servo command for a requested steering angle.
  /// @param steering Angle in radians, normally within the vehicle's steering limits.
  /// @return Normalized servo position. The driver clips commands to its limits within [0, 1].
  virtual double steering2servo(double steering) const = 0;
};

}  // namespace vesc_ackermann

#endif  // VESC_ACKERMANN__STEERING_MAPPING_INTERFACE_HPP_

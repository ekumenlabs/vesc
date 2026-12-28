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

#ifndef VESC_ACKERMANN__LINEAR_STEERING_MAPPING_HPP_
#define VESC_ACKERMANN__LINEAR_STEERING_MAPPING_HPP_

#include <cmath>
#include <stdexcept>

#include "vesc_ackermann/steering_mapping_interface.hpp"

namespace vesc_ackermann
{

/// Applies servo = slope * steering + bias without clipping in either direction.
/// The nominal steering range lies between -bias / slope and (1 - bias) / slope
/// radians, with the endpoints reversed for a negative slope.
class LinearSteeringMapping final : public SteeringMappingInterface
{
public:
  /// Configure the linear calibration.
  /// @param slope Finite, nonzero change in servo position per radian; either sign is valid.
  /// @param bias Finite servo position for straight wheels, typically in [0, 1].
  /// @throws std::invalid_argument If either parameter is non-finite or the slope is zero.
  LinearSteeringMapping(double slope, double bias)
  : slope_(slope), bias_(bias)
  {
    if (!std::isfinite(slope) || slope == 0.0 || !std::isfinite(bias)) {
      throw std::invalid_argument("Steering slope and bias must be finite; slope must be nonzero");
    }
  }

  /// Invert the calibration, extrapolating for servo positions outside [0, 1].
  double servo2steering(double servo) const override
  {
    return (servo - bias_) / slope_;
  }

  /// Apply the calibration, returning values outside [0, 1] for angles beyond the nominal range.
  double steering2servo(double steering) const override
  {
    return slope_ * steering + bias_;
  }

private:
  const double slope_;
  const double bias_;
};

}  // namespace vesc_ackermann

#endif  // VESC_ACKERMANN__LINEAR_STEERING_MAPPING_HPP_

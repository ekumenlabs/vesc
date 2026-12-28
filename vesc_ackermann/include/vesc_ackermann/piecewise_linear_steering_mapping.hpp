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

#ifndef VESC_ACKERMANN__PIECEWISE_LINEAR_STEERING_MAPPING_HPP_
#define VESC_ACKERMANN__PIECEWISE_LINEAR_STEERING_MAPPING_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

#include "vesc_ackermann/steering_mapping_interface.hpp"

namespace vesc_ackermann
{

/// Interpolate paired calibration points in either direction in O(log N) time.
/// Outside the calibrated range, extend the nearest end segment without clipping.
class PiecewiseLinearSteeringMapping final : public SteeringMappingInterface
{
public:
  /// Construct a mapping from at least two pairs of finite values at matching indices.
  /// @param servo Strictly increasing or decreasing servo positions in [0, 1].
  /// @param steering Strictly increasing or decreasing steering angles in radians.
  /// @throws std::invalid_argument For invalid points, unequal lengths or unrepresentable slopes.
  PiecewiseLinearSteeringMapping(
    const std::vector<double> & servo, const std::vector<double> & steering)
  {
    if (servo.size() < 2 || servo.size() != steering.size()) {
      throw std::invalid_argument("Steering calibration requires at least two matching pairs");
    }
    for (std::size_t i = 0; i < servo.size(); ++i) {
      if (!std::isfinite(servo[i]) || servo[i] < 0.0 || servo[i] > 1.0) {
        throw std::invalid_argument("Servo positions must be finite and in [0, 1]");
      }
      if (!std::isfinite(steering[i])) {
        throw std::invalid_argument("Steering angles must be finite");
      }
    }
    forward_ = makeTable(servo, steering);
    inverse_ = makeTable(steering, servo);
  }

  /// Convert a normalized servo position (nominally [0, 1]) to radians.
  double servo2steering(double servo) const override
  {
    return forward_.interpolate(servo);
  }

  /// Convert a steering angle in radians to a potentially out-of-range servo command.
  double steering2servo(double steering) const override
  {
    return inverse_.interpolate(steering);
  }

private:
  struct Table
  {
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> slopes;

    double interpolate(double value) const
    {
      const auto it = std::lower_bound(x.begin(), x.end(), value);
      const std::size_t index = it - x.begin();
      if (it != x.end() && *it == value) {
        return y[index];
      }
      const std::size_t segment = index == 0 ? 0 : std::min(index - 1, slopes.size() - 1);
      return y[segment] + (value - x[segment]) * slopes[segment];
    }
  };

  /// Normalize each direction independently so the search keys are always ascending.
  static Table makeTable(const std::vector<double> & input, const std::vector<double> & output)
  {
    Table table{input, output, {}};
    if (input.front() > input.back()) {
      std::reverse(table.x.begin(), table.x.end());
      std::reverse(table.y.begin(), table.y.end());
    }
    table.slopes.reserve(input.size() - 1);
    for (std::size_t i = 1; i < input.size(); ++i) {
      const double dx = table.x[i] - table.x[i - 1];
      if (dx <= 0.0) {
        throw std::invalid_argument("Both calibration vectors must be strictly monotonic");
      }
      const double slope = (table.y[i] - table.y[i - 1]) / dx;
      if (!std::isfinite(slope)) {
        throw std::invalid_argument("Steering calibration slopes must be finite");
      }
      table.slopes.push_back(slope);
    }
    return table;
  }

  Table forward_;
  Table inverse_;
};

}  // namespace vesc_ackermann

#endif  // VESC_ACKERMANN__PIECEWISE_LINEAR_STEERING_MAPPING_HPP_

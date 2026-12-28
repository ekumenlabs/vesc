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

#include <limits>
#include <stdexcept>
#include <vector>

#include "vesc_ackermann/piecewise_linear_steering_mapping.hpp"

namespace vesc_ackermann
{

struct CalibrationOrder
{
  const char * name;
  std::vector<double> servo;
  std::vector<double> steering;
  double steering_sign;
};

class SteeringMappingOrderTest : public testing::TestWithParam<CalibrationOrder> {};

TEST_P(SteeringMappingOrderTest, MapsKnotsInterpolatesAndExtrapolatesInBothDirections)
{
  const auto & calibration = GetParam();
  const PiecewiseLinearSteeringMapping mapping(calibration.servo, calibration.steering);
  const auto check_pair = [&](double servo, double angle) {
      const double steering = calibration.steering_sign * angle;
      SCOPED_TRACE(servo);
      EXPECT_DOUBLE_EQ(mapping.servo2steering(servo), steering);
      EXPECT_DOUBLE_EQ(mapping.steering2servo(steering), servo);
      EXPECT_DOUBLE_EQ(mapping.steering2servo(mapping.servo2steering(servo)), servo);
      EXPECT_DOUBLE_EQ(mapping.servo2steering(mapping.steering2servo(steering)), steering);
    };

  // Calibration knots.
  check_pair(0.125, -0.75);
  check_pair(0.5, 0.0);
  check_pair(0.75, 0.25);

  // Inside each segment, with slope magnitudes of 2 and 1 respectively.
  check_pair(0.25, -0.5);
  check_pair(0.625, 0.125);

  // Extrapolate beyond the calibration knots to the normalized servo limits.
  check_pair(0.0, -1.0);
  check_pair(1.0, 0.5);

  // Extend both end segments beyond the normalized servo range without clipping.
  check_pair(-0.125, -1.25);
  check_pair(1.25, 0.75);
}

INSTANTIATE_TEST_SUITE_P(
  AllOrders, SteeringMappingOrderTest,
  testing::Values(
    CalibrationOrder{"ServoUpSteeringUp", {0.125, 0.5, 0.75}, {-0.75, 0.0, 0.25}, 1.0},
    CalibrationOrder{"ServoUpSteeringDown", {0.125, 0.5, 0.75}, {0.75, 0.0, -0.25}, -1.0},
    CalibrationOrder{"ServoDownSteeringUp", {0.75, 0.5, 0.125}, {-0.25, 0.0, 0.75}, -1.0},
    CalibrationOrder{"ServoDownSteeringDown", {0.75, 0.5, 0.125}, {0.25, 0.0, -0.75}, 1.0}),
  [](const testing::TestParamInfo<CalibrationOrder> & info) {return info.param.name;});

TEST(PiecewiseLinearSteeringMapping, TwoPointsDefineOneSegment)
{
  const PiecewiseLinearSteeringMapping mapping({0.75, 0.25}, {-0.5, 0.5});
  EXPECT_DOUBLE_EQ(mapping.servo2steering(0.5), 0.0);
  EXPECT_DOUBLE_EQ(mapping.servo2steering(1.25), -1.5);
  EXPECT_DOUBLE_EQ(mapping.steering2servo(1.5), -0.25);
}

TEST(PiecewiseLinearSteeringMapping, RejectsInvalidCalibration)
{
  using Mapping = PiecewiseLinearSteeringMapping;

  // Empty and single-point calibrations cannot define a segment.
  EXPECT_THROW(Mapping({}, {}), std::invalid_argument);
  EXPECT_THROW(Mapping({0.5}, {0.0}), std::invalid_argument);

  // Unequal vector lengths leave a servo position without a matching angle.
  EXPECT_THROW(Mapping({0.0, 1.0}, {0.0}), std::invalid_argument);

  // Servo positions below 0 or above 1 are outside the normalized range.
  EXPECT_THROW(Mapping({-0.1, 1.0}, {0.0, 0.5}), std::invalid_argument);
  EXPECT_THROW(Mapping({0.0, 1.1}, {0.0, 0.5}), std::invalid_argument);

  // Duplicate servo positions make the forward mapping ambiguous; duplicate angles do the same
  // for the inverse mapping.
  EXPECT_THROW(Mapping({0.5, 0.5}, {0.0, 0.5}), std::invalid_argument);
  EXPECT_THROW(Mapping({0.0, 1.0}, {0.5, 0.5}), std::invalid_argument);

  // Neither servo positions nor steering angles may change direction between segments.
  EXPECT_THROW(Mapping({0.0, 1.0, 0.5}, {0.0, 0.1, 0.2}), std::invalid_argument);
  EXPECT_THROW(Mapping({0.0, 0.5, 1.0}, {0.0, 0.2, 0.1}), std::invalid_argument);

  // Both vectors must contain finite values: reject a NaN position or an infinite angle.
  EXPECT_THROW(
    Mapping({0.0, std::numeric_limits<double>::quiet_NaN()}, {0.0, 0.5}), std::invalid_argument);
  EXPECT_THROW(
    Mapping({0.0, 1.0}, {0.0, std::numeric_limits<double>::infinity()}), std::invalid_argument);
}

}  // namespace vesc_ackermann

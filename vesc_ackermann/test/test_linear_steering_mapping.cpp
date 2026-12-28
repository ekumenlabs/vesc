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

#include "vesc_ackermann/linear_steering_mapping.hpp"

namespace vesc_ackermann
{

TEST(LinearSteeringMapping, MapsCenterAndBothDirectionsWithReversedServo)
{
  const LinearSteeringMapping mapping(-1.5, 0.45);
  EXPECT_DOUBLE_EQ(mapping.steering2servo(0.0), 0.45);
  EXPECT_DOUBLE_EQ(mapping.steering2servo(0.2), 0.15);
  EXPECT_DOUBLE_EQ(mapping.servo2steering(0.45), 0.0);
  EXPECT_DOUBLE_EQ(mapping.servo2steering(0.75), -0.2);
}

TEST(LinearSteeringMapping, RoundTripsWithoutClipping)
{
  const LinearSteeringMapping mapping(2.0, 0.5);
  EXPECT_DOUBLE_EQ(mapping.servo2steering(mapping.steering2servo(-0.4)), -0.4);
  EXPECT_DOUBLE_EQ(mapping.steering2servo(mapping.servo2steering(1.0)), 1.0);
}

TEST(LinearSteeringMapping, RejectsInvalidCalibration)
{
  EXPECT_THROW(LinearSteeringMapping(0.0, 0.5), std::invalid_argument);
  EXPECT_THROW(
    LinearSteeringMapping(std::numeric_limits<double>::infinity(), 0.5), std::invalid_argument);
  EXPECT_THROW(
    LinearSteeringMapping(1.0, std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
}

}  // namespace vesc_ackermann

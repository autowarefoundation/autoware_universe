// Copyright 2026 The Autoware Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "autoware/multi_object_tracker/association/adaptive_threshold_cache.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
double expectedDistanceInfluence(double distance_sq)
{
  constexpr double k0 = 0.000121;
  constexpr double k1 = 0.00896;
  constexpr double offset = 0.110;
  return k0 * distance_sq + k1 * std::sqrt(distance_sq) + offset;
}
}  // namespace

TEST(AdaptiveThresholdCacheTest, DistanceInfluenceMatchesSquaredDistanceLookup)
{
  const autoware::multi_object_tracker::AdaptiveThresholdCache cache;

  // Exact bin boundaries: distance_sq = i * 25.0 m^2
  EXPECT_NEAR(cache.getDistanceInfluence(0.0), expectedDistanceInfluence(0.0), 1e-9);
  EXPECT_NEAR(cache.getDistanceInfluence(5.0 * 5.0), expectedDistanceInfluence(25.0), 1e-9);
  EXPECT_NEAR(cache.getDistanceInfluence(10.0 * 10.0), expectedDistanceInfluence(100.0), 1e-9);
  EXPECT_NEAR(cache.getDistanceInfluence(50.0 * 50.0), expectedDistanceInfluence(2500.0), 1e-9);
  EXPECT_NEAR(cache.getDistanceInfluence(150.0 * 150.0), expectedDistanceInfluence(22500.0), 1e-9);

  // Non-square bin index (i = 2 -> distance_sq = 50.0 m^2, distance = sqrt(50) m)
  EXPECT_NEAR(cache.getDistanceInfluence(50.0), expectedDistanceInfluence(50.0), 1e-9);

  // Beyond MAX_DISTANCE (150 m) is capped at the 150 m table entry
  EXPECT_NEAR(
    cache.getDistanceInfluence(200.0 * 200.0), expectedDistanceInfluence(150.0 * 150.0), 1e-9);
}

TEST(AdaptiveThresholdCacheTest, DistanceInfluenceIsMonotonicAndBounded)
{
  const autoware::multi_object_tracker::AdaptiveThresholdCache cache;

  double prev = cache.getDistanceInfluence(0.0);
  EXPECT_GE(prev, 0.11);
  EXPECT_LE(prev, 4.18);

  for (int d = 1; d <= 200; ++d) {
    const double val = cache.getDistanceInfluence(static_cast<double>(d * d));
    EXPECT_GE(val, prev);
    EXPECT_LE(val, 4.18);
    prev = val;
  }
}

TEST(AdaptiveThresholdCacheTest, BEVAreaInfluenceMatchesQuadraticCurveAndCap)
{
  const autoware::multi_object_tracker::AdaptiveThresholdCache cache;

  EXPECT_NEAR(cache.getBEVAreaInfluence(0.0), 0.0, 1e-9);
  EXPECT_NEAR(cache.getBEVAreaInfluence(15.0), 0.1 * 15.0 * 15.0 / 30.0, 1e-9);
  EXPECT_NEAR(cache.getBEVAreaInfluence(30.0), 3.0, 1e-9);
  EXPECT_NEAR(cache.getBEVAreaInfluence(60.0), 3.0, 1e-9);
}

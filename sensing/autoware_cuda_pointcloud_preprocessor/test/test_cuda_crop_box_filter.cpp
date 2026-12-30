// Copyright 2026 NEWSLab, National Taiwan University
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

#include "autoware/cuda_pointcloud_preprocessor/cuda_crop_box_filter/cuda_crop_box_filter.hpp"
#include "autoware/cuda_pointcloud_preprocessor/transform_utils.hpp"

#include <autoware/cuda_utils/cuda_gtest_utils.hpp>
#include <cuda_blackboard/cuda_pointcloud2.hpp>

#include <sensor_msgs/msg/point_field.hpp>

#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::cuda_pointcloud_preprocessor
{
namespace
{

constexpr std::int64_t mem_pool_size = 100'000'000;

struct Xyz
{
  float x;
  float y;
  float z;
};

constexpr CropBoxParameters box{-10.0f, 10.0f, -10.0f, 10.0f, -5.0f, 5.0f, false};
constexpr CropBoxParameters negative_box{-10.0f, 10.0f, -10.0f, 10.0f, -5.0f, 5.0f, true};

bool is_finite(const Xyz & p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool strictly_between(float v, float lo, float hi)
{
  return v > lo && v < hi;
}

/// Host reference: strict bounds, as in the CPU filter.
bool passes(const CropBoxParameters & b, const Xyz & p)
{
  if (!is_finite(p)) {
    return false;
  }
  const bool inside = strictly_between(p.x, b.min_x, b.max_x) &&
                      strictly_between(p.y, b.min_y, b.max_y) &&
                      strictly_between(p.z, b.min_z, b.max_z);
  return b.negative ? !inside : inside;
}

struct HostCloud
{
  std::vector<std::uint8_t> bytes;
  std::uint32_t point_step;
  std::uint32_t xyz_offset;

  [[nodiscard]] std::size_t size() const { return bytes.size() / point_step; }
  [[nodiscard]] Xyz xyz(std::size_t i) const
  {
    Xyz p{};
    std::memcpy(&p, bytes.data() + i * point_step + xyz_offset, sizeof(p));
    return p;
  }
  [[nodiscard]] std::vector<std::uint8_t> point(std::size_t i) const
  {
    const auto begin = bytes.begin() + static_cast<std::ptrdiff_t>(i * point_step);
    return {begin, begin + point_step};
  }
};

/// Every byte outside x, y and z carries a value that identifies its point.
HostCloud make_host_cloud(
  const std::vector<Xyz> & points, std::uint32_t point_step = 16, std::uint32_t xyz_offset = 0)
{
  HostCloud cloud{{}, point_step, xyz_offset};
  cloud.bytes.resize(points.size() * point_step);
  for (std::size_t i = 0; i < points.size(); ++i) {
    for (std::size_t b = 0; b < point_step; ++b) {
      cloud.bytes[i * point_step + b] = static_cast<std::uint8_t>(i * 31 + b * 7);
    }
    std::memcpy(cloud.bytes.data() + i * point_step + xyz_offset, &points[i], sizeof(Xyz));
  }
  return cloud;
}

cuda_blackboard::CudaPointCloud2 to_device(const HostCloud & host)
{
  cuda_blackboard::CudaPointCloud2 cloud;
  cloud.header.frame_id = "lidar";
  const char * names[] = {"x", "y", "z"};
  for (std::uint32_t i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField field;
    field.name = names[i];
    field.offset = host.xyz_offset + i * 4;
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.point_step = host.point_step;
  cloud.height = 1;
  cloud.width = static_cast<std::uint32_t>(host.size());
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_dense = false;
  if (!host.bytes.empty()) {
    cloud.data = cuda_blackboard::make_unique<std::uint8_t[]>(host.bytes.size());
    EXPECT_EQ(
      cudaMemcpy(cloud.data.get(), host.bytes.data(), host.bytes.size(), cudaMemcpyHostToDevice),
      cudaSuccess);
  }
  return cloud;
}

HostCloud to_host(const cuda_blackboard::CudaPointCloud2 & cloud, std::uint32_t xyz_offset = 0)
{
  HostCloud host{{}, cloud.point_step, xyz_offset};
  host.bytes.resize(static_cast<std::size_t>(cloud.width) * cloud.height * cloud.point_step);
  if (!host.bytes.empty()) {
    EXPECT_EQ(
      cudaMemcpy(host.bytes.data(), cloud.data.get(), host.bytes.size(), cudaMemcpyDeviceToHost),
      cudaSuccess);
  }
  return host;
}

std::vector<Xyz> random_points(std::size_t count, float range)
{
  std::mt19937 engine(42);
  std::uniform_real_distribution<float> distribution(-range, range);
  std::vector<Xyz> points(count);
  for (auto & p : points) {
    p = {distribution(engine), distribution(engine), distribution(engine)};
  }
  return points;
}

/// The output must be exactly the input points that pass every box, whole and in input order.
void expect_same_as_reference(
  CudaCropBoxFilter & filter, const std::vector<CropBoxParameters> & boxes, const HostCloud & input)
{
  const auto result = filter.filter(to_device(input));
  std::vector<std::uint8_t> expected;
  for (std::size_t i = 0; i < input.size(); ++i) {
    bool keep = true;
    for (const auto & b : boxes) {
      keep = keep && passes(b, input.xyz(i));
    }
    if (keep) {
      const auto point = input.point(i);
      expected.insert(expected.end(), point.begin(), point.end());
    }
  }
  EXPECT_EQ(to_host(*result.cloud).bytes, expected);
  EXPECT_EQ(result.cloud->height, 1u);
  EXPECT_EQ(result.cloud->row_step, result.cloud->width * result.cloud->point_step);
  EXPECT_TRUE(result.cloud->is_dense);
}

class CudaCropBoxFilterTest : public autoware::cuda_utils::CudaTest
{
};

TEST_F(CudaCropBoxFilterTest, BoundsAreExclusiveOnAllSixFaces)
{
  const std::vector<Xyz> faces = {{-10.0f, 0.0f, 0.0f}, {10.0f, 0.0f, 0.0f}, {0.0f, -10.0f, 0.0f},
                                  {0.0f, 10.0f, 0.0f},  {0.0f, 0.0f, -5.0f}, {0.0f, 0.0f, 5.0f}};
  CudaCropBoxFilter filter({box}, mem_pool_size);
  EXPECT_EQ(filter.filter(to_device(make_host_cloud(faces))).cloud->width, 0u);

  CudaCropBoxFilter negative_filter({negative_box}, mem_pool_size);
  EXPECT_EQ(negative_filter.filter(to_device(make_host_cloud(faces))).cloud->width, faces.size());

  std::vector<Xyz> just_inside;
  for (const auto & p : faces) {
    just_inside.push_back(
      {std::nextafter(p.x, 0.0f), std::nextafter(p.y, 0.0f), std::nextafter(p.z, 0.0f)});
  }
  EXPECT_EQ(
    filter.filter(to_device(make_host_cloud(just_inside))).cloud->width, just_inside.size());
}

TEST_F(CudaCropBoxFilterTest, MatchesReferenceForEveryCopyWidth)
{
  // 16 and 32 are copied in 16-byte chunks, 20 in 4-byte ones, 18 and 13 byte by byte
  for (const std::uint32_t point_step : {16u, 32u, 20u, 18u, 13u}) {
    SCOPED_TRACE(point_step);
    const auto input = make_host_cloud(random_points(100'000, 20.0f), point_step);
    for (const auto & b : {box, negative_box}) {
      CudaCropBoxFilter filter({b}, mem_pool_size);
      expect_same_as_reference(filter, {b}, input);
    }
  }
}

TEST_F(CudaCropBoxFilterTest, KeepsOnlyPointsThatPassEveryBox)
{
  const CropBoxParameters ego{-2.0f, 2.0f, -1.0f, 1.0f, -2.0f, 2.0f, true};
  const std::vector<CropBoxParameters> boxes = {box, ego};
  CudaCropBoxFilter filter(boxes, mem_pool_size);
  expect_same_as_reference(filter, boxes, make_host_cloud(random_points(50'000, 12.0f)));
}

TEST_F(CudaCropBoxFilterTest, ReusedFilterDoesNotDependOnEarlierFrames)
{
  CudaCropBoxFilter filter({box}, mem_pool_size);
  for (const std::size_t count : {50'000u, 1u, 257u, 120'000u, 3u}) {
    SCOPED_TRACE(count);
    expect_same_as_reference(filter, {box}, make_host_cloud(random_points(count, 15.0f)));
  }
}

TEST_F(CudaCropBoxFilterTest, NonFinitePointsAreDroppedAndCounted)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  const auto input = make_host_cloud(
    {{nan, 0.0f, 0.0f},
     {0.0f, nan, 0.0f},
     {1.0f, 1.0f, 1.0f},
     {0.0f, 0.0f, -inf},
     {50.0f, 50.0f, 50.0f},
     {inf, 0.0f, 0.0f}});

  for (const auto & b : {box, negative_box}) {
    CudaCropBoxFilter filter({b}, mem_pool_size);
    expect_same_as_reference(filter, {b}, input);
    EXPECT_EQ(filter.filter(to_device(input)).num_nan_points, 4);
  }
}

TEST_F(CudaCropBoxFilterTest, CropsAndOutputsInTheTargetFrame)
{
  // 90 degrees about z, then 5 m along x: (x, y, z) becomes (5 - y, x, z)
  geometry_msgs::msg::Transform transform;
  transform.translation.x = 5.0;
  transform.rotation.z = std::sqrt(0.5);
  transform.rotation.w = std::sqrt(0.5);

  // At an offset, so that the write-back is checked against the layout too
  const auto input = make_host_cloud(
    {{0.0f, 12.0f, 1.0f},   // to (-7, 0, 1): outside before the transform, inside after
     {0.0f, -6.0f, 0.0f},   // to (11, 0, 0): inside before, outside after
     {3.0f, 4.0f, -2.0f}},  // to (1, 3, -2)
    24, 8);
  CudaCropBoxFilter filter({box}, mem_pool_size);
  const auto result = filter.filter(to_device(input), to_transform_struct(transform));
  const auto output = to_host(*result.cloud, 8);

  ASSERT_EQ(output.size(), 2u);
  const Xyz expected[] = {{-7.0f, 0.0f, 1.0f}, {1.0f, 3.0f, -2.0f}};
  const std::size_t source[] = {0, 2};
  for (std::size_t i = 0; i < 2; ++i) {
    const auto p = output.xyz(i);
    EXPECT_NEAR(p.x, expected[i].x, 1e-5f);
    EXPECT_NEAR(p.y, expected[i].y, 1e-5f);
    EXPECT_NEAR(p.z, expected[i].z, 1e-5f);
    for (std::size_t b = 0; b < output.point_step; ++b) {
      if (b < 8 || b >= 20) {
        EXPECT_EQ(output.point(i)[b], input.point(source[i])[b]) << "byte " << b;
      }
    }
  }
}

TEST_F(CudaCropBoxFilterTest, HandlesEmptyInputAndEmptyOutput)
{
  CudaCropBoxFilter filter({box}, mem_pool_size);
  for (const auto & points : {std::vector<Xyz>{}, std::vector<Xyz>{{100.0f, 0.0f, 0.0f}}}) {
    const auto input = to_device(make_host_cloud(points));
    const auto result = filter.filter(input);
    EXPECT_EQ(result.cloud->width, 0u);
    EXPECT_EQ(result.cloud->row_step, 0u);
    EXPECT_EQ(result.cloud->fields, input.fields);
  }
}

TEST_F(CudaCropBoxFilterTest, RejectsCloudsWithoutFloatCoordinates)
{
  CudaCropBoxFilter filter({box}, mem_pool_size);
  const auto host = make_host_cloud({{0.0f, 0.0f, 0.0f}});

  auto wrong_type = to_device(host);
  wrong_type.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT64;
  EXPECT_THROW(filter.filter(wrong_type), std::invalid_argument);

  auto missing = to_device(host);
  missing.fields.pop_back();
  EXPECT_THROW(filter.filter(missing), std::invalid_argument);

  auto overrun = to_device(host);
  overrun.fields[0].offset = overrun.point_step - 2;
  EXPECT_THROW(filter.filter(overrun), std::invalid_argument);

  auto reordered = to_device(host);
  std::swap(reordered.fields[0], reordered.fields[2]);
  EXPECT_EQ(filter.filter(reordered).cloud->width, 1u);
}

TEST_F(CudaCropBoxFilterTest, RejectsInvalidConfiguration)
{
  EXPECT_THROW(CudaCropBoxFilter({}, mem_pool_size), std::invalid_argument);
  EXPECT_THROW(CudaCropBoxFilter({box}, -1), std::invalid_argument);
}

}  // namespace
}  // namespace autoware::cuda_pointcloud_preprocessor

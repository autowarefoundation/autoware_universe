// Copyright 2024 TIER IV, Inc.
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

#include "autoware/pointcloud_preprocessor/pointcloud_accumulator/pointcloud_accumulator_node.hpp"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace
{
bool has_same_layout(
  const sensor_msgs::msg::PointCloud2 & a, const sensor_msgs::msg::PointCloud2 & b)
{
  return a.fields == b.fields && a.point_step == b.point_step && a.is_bigendian == b.is_bigendian;
}

// Append the points of the cloud, without the padding at the end of its rows.
void append_points(const sensor_msgs::msg::PointCloud2 & cloud, std::vector<uint8_t> & data)
{
  const auto row_size = static_cast<std::size_t>(cloud.width) * cloud.point_step;
  for (std::size_t row = 0; row < cloud.height; ++row) {
    const auto row_begin = cloud.data.begin() + static_cast<std::ptrdiff_t>(row * cloud.row_step);
    data.insert(data.end(), row_begin, row_begin + static_cast<std::ptrdiff_t>(row_size));
  }
}
}  // namespace

namespace autoware::pointcloud_preprocessor
{
PointcloudAccumulatorComponent::PointcloudAccumulatorComponent(const rclcpp::NodeOptions & options)
: Filter("PointcloudAccumulator", options)
{
  // set initial parameters
  {
    accumulation_time_sec_ = declare_parameter<double>("accumulation_time_sec");
    pointcloud_buffer_.set_capacity(
      static_cast<size_t>(declare_parameter<int64_t>("pointcloud_buffer_size")));
  }

  using std::placeholders::_1;
  set_param_res_ = this->add_on_set_parameters_callback(
    std::bind(&PointcloudAccumulatorComponent::param_callback, this, _1));
}

void PointcloudAccumulatorComponent::filter(
  const PointCloud2ConstPtr & input, const IndicesPtr & indices, PointCloud2 & output)
{
  std::scoped_lock lock(mutex_);
  if (indices) {
    RCLCPP_WARN(get_logger(), "Indices are not supported and will be ignored");
  }
  pointcloud_buffer_.push_front(input);
  rclcpp::Time last_time = input->header.stamp;

  // The output keeps all the fields of the input. Clouds with another layout cannot be joined
  // to it, so they are skipped.
  output.header = input->header;
  output.fields = input->fields;
  output.is_bigendian = input->is_bigendian;
  output.point_step = input->point_step;
  output.is_dense = true;
  output.data.clear();
  for (size_t i = 0; i < pointcloud_buffer_.size(); i++) {
    const auto & cloud = *pointcloud_buffer_.at(i);
    if (accumulation_time_sec_ < (last_time - cloud.header.stamp).seconds()) {
      break;
    }
    if (!has_same_layout(cloud, *input)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Skipping a buffered pointcloud whose fields differ from the latest input.");
      continue;
    }
    append_points(cloud, output.data);
    output.is_dense = output.is_dense && cloud.is_dense;
  }
  output.height = 1;
  output.width =
    output.point_step == 0 ? 0 : static_cast<uint32_t>(output.data.size() / output.point_step);
  output.row_step = output.width * output.point_step;
}

rcl_interfaces::msg::SetParametersResult PointcloudAccumulatorComponent::param_callback(
  const std::vector<rclcpp::Parameter> & p)
{
  std::scoped_lock lock(mutex_);

  if (get_param(p, "accumulation_time_sec", accumulation_time_sec_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new accumulation time to: %f.", accumulation_time_sec_);
  }
  int pointcloud_buffer_size;
  if (get_param(p, "pointcloud_buffer_size", pointcloud_buffer_size)) {
    pointcloud_buffer_.set_capacity((size_t)pointcloud_buffer_size);
    RCLCPP_DEBUG(get_logger(), "Setting new buffer size to: %d.", pointcloud_buffer_size);
  }

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";

  return result;
}
}  // namespace autoware::pointcloud_preprocessor

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::pointcloud_preprocessor::PointcloudAccumulatorComponent)

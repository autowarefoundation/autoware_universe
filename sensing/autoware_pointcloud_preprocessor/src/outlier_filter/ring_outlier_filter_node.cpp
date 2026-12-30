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

#include "autoware/pointcloud_preprocessor/outlier_filter/ring_outlier_filter_node.hpp"

#include "autoware/point_types/types.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/azimuth_order_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/latency_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/diagnostics/pass_rate_diagnostics.hpp"
#include "autoware/pointcloud_preprocessor/utility/azimuth.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::pointcloud_preprocessor
{
using autoware::point_types::PointXYZIRADRT;

namespace
{
using autoware::point_types::PointXYZIRCAEDT;

// Returns the number of points skipped because their channel is out of range
size_t group_points_by_ring(
  const sensor_msgs::msg::PointCloud2 & input, const size_t channel_offset,
  const size_t max_points_num_per_ring, std::vector<std::vector<size_t>> & ring2indices)
{
  // is_valid() already rejects this, but faster_filter() can also be called directly
  if (input.point_step == 0) {
    return 0;
  }

  for (auto & indices : ring2indices) {
    indices.reserve(max_points_num_per_ring);
  }

  const uint8_t * const input_data = input.data.data();
  const size_t input_size = input.data.size();
  size_t num_points_with_invalid_ring = 0;
  for (size_t data_idx = 0; data_idx + channel_offset + sizeof(uint16_t) <= input_size;
       data_idx += input.point_step) {
    const uint16_t ring =
      *reinterpret_cast<const uint16_t *>(input_data + data_idx + channel_offset);
    if (ring >= ring2indices.size()) {
      ++num_points_with_invalid_ring;
      continue;
    }
    ring2indices[ring].push_back(data_idx);
  }
  return num_points_with_invalid_ring;
}

std::vector<pcl::PointCloud<PointXYZIRCAEDT>> split_points_by_ring(
  const pcl::PointCloud<PointXYZIRCAEDT> & cloud, const uint32_t vertical_bins)
{
  std::vector<pcl::PointCloud<PointXYZIRCAEDT>> ring_point_clouds(vertical_bins);
  for (const auto & point : cloud.points) {
    if (point.channel < vertical_bins) {
      ring_point_clouds[point.channel].push_back(point);
    }
  }
  return ring_point_clouds;
}

// Float rounding can give num_bins for an azimuth just below max_azimuth.
// num_bins > 0 is guaranteed by validate_visibility_param().
uint32_t to_bin_index(
  const float azimuth, const float min_azimuth, const float resolution, const uint32_t num_bins)
{
  return std::min(static_cast<uint32_t>((azimuth - min_azimuth) / resolution), num_bins - 1);
}
}  // namespace

RingOutlierFilterComponent::RingOutlierFilterComponent(const rclcpp::NodeOptions & options)
: Filter("RingOutlierFilter", options)
{
  // initialize debug tool
  {
    using autoware_utils::DebugPublisher;
    using autoware_utils::StopWatch;
    stop_watch_ptr_ = std::make_unique<StopWatch<std::chrono::milliseconds>>();
    debug_publisher_ = std::make_unique<DebugPublisher>(this, "ring_outlier_filter");
    {
      rclcpp::PublisherOptions pub_options;
      pub_options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
      outlier_pointcloud_publisher_ =
        this->create_publisher<PointCloud2>("debug/ring_outlier_filter", 1, pub_options);
    }
    visibility_pub_ = create_publisher<autoware_internal_debug_msgs::msg::Float32Stamped>(
      "ring_outlier_filter/debug/visibility", rclcpp::SensorDataQoS());
    stop_watch_ptr_->tic("cyclic_time");
    stop_watch_ptr_->tic("processing_time");
  }

  // set initial parameters
  {
    distance_ratio_ = declare_parameter<double>("distance_ratio");
    object_length_threshold_ = declare_parameter<double>("object_length_threshold");
    max_rings_num_ = static_cast<uint16_t>(declare_parameter<int64_t>("max_rings_num"));
    max_points_num_per_ring_ =
      static_cast<size_t>(declare_parameter<int64_t>("max_points_num_per_ring"));

    publish_outlier_pointcloud_ = declare_parameter<bool>("publish_outlier_pointcloud");

    visibility_param_.min_azimuth_deg = declare_parameter<float>("min_azimuth_deg");
    visibility_param_.max_azimuth_deg = declare_parameter<float>("max_azimuth_deg");
    max_distance_ = declare_parameter<float>("max_distance");
    visibility_param_.vertical_bins = declare_parameter<int>("vertical_bins");
    visibility_param_.horizontal_bins = declare_parameter<int>("horizontal_bins");
    noise_threshold_ = declare_parameter<int>("noise_threshold");
    processing_time_threshold_sec_ = declare_parameter<float>("processing_time_threshold_sec");

    std::string reason;
    if (!validate_visibility_param(visibility_param_, reason)) {
      throw std::invalid_argument(reason);
    }
  }

  // Diagnostic
  diagnostics_interface_ =
    std::make_unique<autoware_utils::DiagnosticsInterface>(this, this->get_fully_qualified_name());

  using std::placeholders::_1;
  set_param_res_ = this->add_on_set_parameters_callback(
    std::bind(&RingOutlierFilterComponent::param_callback, this, _1));
}

// TODO(sykwer): Temporary Implementation: Rename this function to `filter()` when all the filter
// nodes conform to new API. Then delete the old `filter()` defined below.
void RingOutlierFilterComponent::faster_filter(
  const PointCloud2ConstPtr & input, const IndicesPtr & unused_indices, PointCloud2 & output,
  const TransformInfo & transform_info)
{
  std::scoped_lock lock(mutex_);
  if (unused_indices) {
    RCLCPP_WARN(get_logger(), "Indices are not supported and will be ignored");
  }
  stop_watch_ptr_->toc("processing_time", true);

  output.point_step = sizeof(OutputPointType);
  output.data.resize(output.point_step * input->width);
  size_t output_size = 0;
  const uint8_t * const input_data = input->data.data();
  uint8_t * const output_data = output.data.data();

  pcl::PointCloud<InputPointType>::Ptr outlier_pcl(new pcl::PointCloud<InputPointType>);

  const auto input_channel_offset =
    input->fields.at(static_cast<size_t>(InputPointIndex::Channel)).offset;
  const auto input_azimuth_offset =
    input->fields.at(static_cast<size_t>(InputPointIndex::Azimuth)).offset;
  const auto input_distance_offset =
    input->fields.at(static_cast<size_t>(InputPointIndex::Distance)).offset;
  const auto input_intensity_offset =
    input->fields.at(static_cast<size_t>(InputPointIndex::Intensity)).offset;
  const auto input_return_type_offset =
    input->fields.at(static_cast<size_t>(InputPointIndex::ReturnType)).offset;

  std::vector<std::vector<size_t>> ring2indices(max_rings_num_);
  const size_t num_points_with_invalid_ring =
    group_points_by_ring(*input, input_channel_offset, max_points_num_per_ring_, ring2indices);
  if (num_points_with_invalid_ring > 0) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Skipped %zu points whose channel is not less than max_rings_num (%u).",
      num_points_with_invalid_ring, static_cast<unsigned int>(max_rings_num_));
  }

  // walk range: [walk_first_idx, walk_last_idx]
  int walk_first_idx = 0;
  int walk_last_idx = -1;

  // Rings whose points are not in scan order. The walk below compares consecutive points only, so
  // such input is still processed, but it is reported because valid points may be removed. With one
  // sample every 8 steps, rings of fewer than about 80 points are not judged (see min_steps).
  // Counting every step instead costs about 45% of the walk loop.
  int checked_ring_count = 0;
  int unordered_ring_count = 0;

  for (const auto & indices : ring2indices) {
    if (indices.size() < 2) continue;

    walk_first_idx = 0;
    utils::AzimuthOrderCounter azimuth_order;

    for (size_t idx = 0U; idx < indices.size() - 1; ++idx) {
      const size_t & current_data_idx = indices[idx];
      const size_t & next_data_idx = indices[idx + 1];
      walk_last_idx = idx;

      // if(std::abs(iter->distance - (iter+1)->distance) <= std::sqrt(iter->distance) * 0.08)

      const float & current_azimuth =
        *reinterpret_cast<const float *>(input_data + current_data_idx + input_azimuth_offset);
      const float & next_azimuth =
        *reinterpret_cast<const float *>(input_data + next_data_idx + input_azimuth_offset);
      // Unsigned, so that azimuths decreasing along the ring are handled like increasing ones
      const float azimuth_diff = utils::azimuth_distance(current_azimuth, next_azimuth);
      azimuth_order.add_sampled(idx, current_azimuth, next_azimuth);

      const float & current_distance =
        *reinterpret_cast<const float *>(input_data + current_data_idx + input_distance_offset);
      const float & next_distance =
        *reinterpret_cast<const float *>(input_data + next_data_idx + input_distance_offset);

      if (
        std::max(current_distance, next_distance) <
          std::min(current_distance, next_distance) * distance_ratio_ &&
        azimuth_diff < 1.0 * (M_PI / 180.0)) {  // one degree
        continue;                               // Determined to be included in the same walk
      }

      if (is_cluster(input, std::make_pair(indices[walk_first_idx], indices[walk_last_idx]))) {
        for (int i = walk_first_idx; i <= walk_last_idx; i++) {
          auto output_ptr = reinterpret_cast<OutputPointType *>(output_data + output_size);
          auto input_ptr = reinterpret_cast<const InputPointType *>(input_data + indices[i]);

          if (transform_info.need_transform) {
            Eigen::Vector4f p(input_ptr->x, input_ptr->y, input_ptr->z, 1);
            p = transform_info.eigen_transform * p;
            output_ptr->x = p[0];
            output_ptr->y = p[1];
            output_ptr->z = p[2];
          } else {
            output_ptr->x = input_ptr->x;
            output_ptr->y = input_ptr->y;
            output_ptr->z = input_ptr->z;
          }
          const std::uint8_t & intensity = *reinterpret_cast<const std::uint8_t *>(
            input_data + indices[i] + input_intensity_offset);
          output_ptr->intensity = intensity;

          const std::uint8_t & return_type = *reinterpret_cast<const std::uint8_t *>(
            input_data + indices[i] + input_return_type_offset);
          output_ptr->return_type = return_type;

          const std::uint16_t & channel = *reinterpret_cast<const std::uint16_t *>(
            input_data + indices[i] + input_channel_offset);
          output_ptr->channel = channel;

          output_size += output.point_step;
        }
      } else if (publish_outlier_pointcloud_) {
        for (int i = walk_first_idx; i <= walk_last_idx; i++) {
          auto input_ptr = reinterpret_cast<const InputPointType *>(input_data + indices[i]);
          InputPointType outlier_point = *input_ptr;

          if (transform_info.need_transform) {
            Eigen::Vector4f p(input_ptr->x, input_ptr->y, input_ptr->z, 1);
            p = transform_info.eigen_transform * p;
            outlier_point.x = p[0];
            outlier_point.y = p[1];
            outlier_point.z = p[2];
          }

          outlier_pcl->push_back(outlier_point);
        }
      }

      walk_first_idx = idx + 1;
    }

    ++checked_ring_count;
    unordered_ring_count += static_cast<int>(!azimuth_order.is_ordered());

    // The last point of the ring ends the last walk. It is never empty: walk_first_idx is at most
    // indices.size() - 1.
    walk_last_idx = static_cast<int>(indices.size()) - 1;

    if (is_cluster(input, std::make_pair(indices[walk_first_idx], indices[walk_last_idx]))) {
      for (int i = walk_first_idx; i <= walk_last_idx; i++) {
        auto output_ptr = reinterpret_cast<OutputPointType *>(output_data + output_size);
        auto input_ptr = reinterpret_cast<const InputPointType *>(input_data + indices[i]);

        if (transform_info.need_transform) {
          Eigen::Vector4f p(input_ptr->x, input_ptr->y, input_ptr->z, 1);
          p = transform_info.eigen_transform * p;
          output_ptr->x = p[0];
          output_ptr->y = p[1];
          output_ptr->z = p[2];
        } else {
          output_ptr->x = input_ptr->x;
          output_ptr->y = input_ptr->y;
          output_ptr->z = input_ptr->z;
        }
        const std::uint8_t & intensity =
          *reinterpret_cast<const std::uint8_t *>(input_data + indices[i] + input_intensity_offset);
        output_ptr->intensity = intensity;

        const std::uint8_t & return_type = *reinterpret_cast<const std::uint8_t *>(
          input_data + indices[i] + input_return_type_offset);
        output_ptr->return_type = return_type;

        const std::uint16_t & channel =
          *reinterpret_cast<const std::uint16_t *>(input_data + indices[i] + input_channel_offset);
        output_ptr->channel = channel;

        output_size += output.point_step;
      }
    } else if (publish_outlier_pointcloud_) {
      for (int i = walk_first_idx; i <= walk_last_idx; i++) {
        auto input_ptr = reinterpret_cast<const InputPointType *>(input_data + indices[i]);
        InputPointType outlier_point = *input_ptr;
        if (transform_info.need_transform) {
          Eigen::Vector4f p(input_ptr->x, input_ptr->y, input_ptr->z, 1);
          p = transform_info.eigen_transform * p;
          outlier_point.x = p[0];
          outlier_point.y = p[1];
          outlier_point.z = p[2];
        }

        outlier_pcl->push_back(outlier_point);
      }
    }
  }

  set_up_pointcloud_format(input, output, output_size);

  warn_rings_not_in_scan_order(checked_ring_count, unordered_ring_count);

  publish_outlier_pointcloud(*outlier_pcl, input->header);

  const double cyclic_time_ms = stop_watch_ptr_->toc("cyclic_time", true);
  const double processing_time_ms = stop_watch_ptr_->toc("processing_time", true);
  const double pipeline_latency_ms =
    std::chrono::duration<double, std::milli>(
      std::chrono::nanoseconds((this->get_clock()->now() - input->header.stamp).nanoseconds()))
      .count();

  publish_debug_times(cyclic_time_ms, processing_time_ms, pipeline_latency_ms);

  auto latency_diagnostics = std::make_shared<LatencyDiagnostics>(
    input->header.stamp, processing_time_ms, pipeline_latency_ms,
    processing_time_threshold_sec_ * 1000.0);

  auto pass_rate_diagnostics = std::make_shared<PassRateDiagnostics>(
    static_cast<int>(input->width * input->height), static_cast<int>(output.width * output.height));
  auto azimuth_order_diagnostics =
    std::make_shared<AzimuthOrderDiagnostics>(checked_ring_count, unordered_ring_count);
  publish_diagnostics({latency_diagnostics, pass_rate_diagnostics, azimuth_order_diagnostics});
}

void RingOutlierFilterComponent::publish_outlier_pointcloud(
  const pcl::PointCloud<InputPointType> & outlier_pcl, const std_msgs::msg::Header & header)
{
  if (!publish_outlier_pointcloud_) {
    return;
  }
  PointCloud2 outlier;
  pcl::toROSMsg(outlier_pcl, outlier);
  outlier.header = header;
  outlier_pointcloud_publisher_->publish(outlier);

  autoware_internal_debug_msgs::msg::Float32Stamped visibility_msg;
  visibility_msg.data = calculate_visibility_score(outlier);
  visibility_msg.stamp = header.stamp;
  visibility_pub_->publish(visibility_msg);
}

void RingOutlierFilterComponent::publish_debug_times(
  const double cyclic_time_ms, const double processing_time_ms, const double pipeline_latency_ms)
{
  if (!debug_publisher_) {
    return;
  }
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/cyclic_time_ms", cyclic_time_ms);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/processing_time_ms", processing_time_ms);
  debug_publisher_->publish<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "debug/pipeline_latency_ms", pipeline_latency_ms);
}

void RingOutlierFilterComponent::warn_rings_not_in_scan_order(
  const int checked_ring_count, const int unordered_ring_count)
{
  if (unordered_ring_count == 0) {
    return;
  }
  RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 5000,
    "%d of %d rings are not in scan order: their azimuth goes back and forth. The points of each "
    "ring must be sorted by azimuth (increasing or decreasing), or valid points may be removed.",
    unordered_ring_count, checked_ring_count);
}

void RingOutlierFilterComponent::publish_diagnostics(
  const std::vector<std::shared_ptr<const DiagnosticsBase>> & diagnostics)
{
  diagnostics_interface_->clear();

  std::string message;
  int worst_level = diagnostic_msgs::msg::DiagnosticStatus::OK;

  for (const auto & diag : diagnostics) {
    diag->add_to_interface(*diagnostics_interface_);
    if (const auto status = diag->evaluate_status(); status.has_value()) {
      worst_level = std::max(worst_level, status->first);
      if (!message.empty()) {
        message += " / ";
      }
      message += status->second;
    }
  }

  if (message.empty()) {
    message = "RingOutlierFilter operating normally";
  }

  diagnostics_interface_->update_level_and_message(static_cast<int8_t>(worst_level), message);
  diagnostics_interface_->publish(this->get_clock()->now());
}

// TODO(sykwer): Temporary Implementation: Delete this function definition when all the filter nodes
// conform to new API
void RingOutlierFilterComponent::filter(
  const PointCloud2ConstPtr & input, [[maybe_unused]] const IndicesPtr & indices,
  PointCloud2 & output)
{
  (void)input;
  (void)indices;
  (void)output;
}

bool RingOutlierFilterComponent::validate_visibility_param(
  const VisibilityParam & param, std::string & reason)
{
  if (param.vertical_bins < 1) {
    reason = "vertical_bins must be at least 1";
    return false;
  }
  if (param.horizontal_bins < 1) {
    reason = "horizontal_bins must be at least 1";
    return false;
  }
  if (!(param.min_azimuth_deg < param.max_azimuth_deg)) {
    reason = "min_azimuth_deg must be less than max_azimuth_deg";
    return false;
  }
  return true;
}

rcl_interfaces::msg::SetParametersResult RingOutlierFilterComponent::param_callback(
  const std::vector<rclcpp::Parameter> & p)
{
  std::scoped_lock lock(mutex_);

  rcl_interfaces::msg::SetParametersResult result;

  // Check the new values together before applying any of them
  VisibilityParam new_visibility_param = visibility_param_;
  get_param(p, "vertical_bins", new_visibility_param.vertical_bins);
  get_param(p, "horizontal_bins", new_visibility_param.horizontal_bins);
  get_param(p, "min_azimuth_deg", new_visibility_param.min_azimuth_deg);
  get_param(p, "max_azimuth_deg", new_visibility_param.max_azimuth_deg);
  std::string reason;
  if (!validate_visibility_param(new_visibility_param, reason)) {
    result.successful = false;
    result.reason = reason;
    return result;
  }

  if (get_param(p, "distance_ratio", distance_ratio_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new distance ratio to: %f.", distance_ratio_);
  }
  if (get_param(p, "object_length_threshold", object_length_threshold_)) {
    RCLCPP_DEBUG(
      get_logger(), "Setting new object length threshold to: %f.", object_length_threshold_);
  }
  if (get_param(p, "publish_outlier_pointcloud", publish_outlier_pointcloud_)) {
    RCLCPP_DEBUG(
      get_logger(), "Setting new publish_outlier_pointcloud to: %d.", publish_outlier_pointcloud_);
  }
  if (get_param(p, "vertical_bins", visibility_param_.vertical_bins)) {
    RCLCPP_DEBUG(
      get_logger(), "Setting new vertical_bins to: %d.", visibility_param_.vertical_bins);
  }
  if (get_param(p, "horizontal_bins", visibility_param_.horizontal_bins)) {
    RCLCPP_DEBUG(
      get_logger(), "Setting new horizontal_bins to: %d.", visibility_param_.horizontal_bins);
  }
  if (get_param(p, "noise_threshold", noise_threshold_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new noise_threshold to: %d.", noise_threshold_);
  }
  if (get_param(p, "max_azimuth_deg", visibility_param_.max_azimuth_deg)) {
    RCLCPP_DEBUG(
      get_logger(), "Setting new max_azimuth_deg to: %f.", visibility_param_.max_azimuth_deg);
  }
  if (get_param(p, "min_azimuth_deg", visibility_param_.min_azimuth_deg)) {
    RCLCPP_DEBUG(
      get_logger(), "Setting new min_azimuth_deg to: %f.", visibility_param_.min_azimuth_deg);
  }
  if (get_param(p, "max_distance", max_distance_)) {
    RCLCPP_DEBUG(get_logger(), "Setting new max_distance to: %f.", max_distance_);
  }

  result.successful = true;
  result.reason = "success";

  return result;
}

void RingOutlierFilterComponent::set_up_pointcloud_format(
  const PointCloud2ConstPtr & input, PointCloud2 & formatted_points, size_t points_size)
{
  formatted_points.data.resize(points_size);
  // Note that `input->header.frame_id` is data before converted when `transform_info.need_transform
  // == true`
  formatted_points.header.frame_id =
    !tf_input_frame_.empty() ? tf_input_frame_ : tf_input_orig_frame_;
  formatted_points.height = 1;
  formatted_points.width =
    static_cast<uint32_t>(formatted_points.data.size() / formatted_points.point_step);
  formatted_points.row_step = formatted_points.width * formatted_points.point_step;
  formatted_points.is_bigendian = input->is_bigendian;
  formatted_points.is_dense = input->is_dense;

  // This is a hack to get the correct fields in the output point cloud without creating the fields
  // manually
  sensor_msgs::msg::PointCloud2 msg_aux;
  pcl::toROSMsg(pcl::PointCloud<OutputPointType>(), msg_aux);
  formatted_points.fields = msg_aux.fields;
}

float RingOutlierFilterComponent::calculate_visibility_score(
  const sensor_msgs::msg::PointCloud2 & input) const
{
  pcl::PointCloud<InputPointType>::Ptr input_cloud(new pcl::PointCloud<InputPointType>);
  pcl::fromROSMsg(input, *input_cloud);

  const uint32_t vertical_bins = visibility_param_.vertical_bins;
  const uint32_t horizontal_bins = visibility_param_.horizontal_bins;
  const float max_azimuth = visibility_param_.max_azimuth_deg * (M_PI / 180.f);
  const float min_azimuth = visibility_param_.min_azimuth_deg * (M_PI / 180.f);

  const float horizontal_resolution =
    (max_azimuth - min_azimuth) / static_cast<float>(horizontal_bins);

  const auto ring_point_clouds = split_points_by_ring(*input_cloud, vertical_bins);
  cv::Mat frequency_image(cv::Size(horizontal_bins, vertical_bins), CV_8UC1, cv::Scalar(0));

  // Calculate frequency for each bin in each ring
  for (const auto & ring_points : ring_point_clouds) {
    if (ring_points.empty()) continue;

    const uint ring_id = ring_points.front().channel;
    std::vector<int> frequency_in_ring(horizontal_bins, 0);

    for (const auto & point : ring_points.points) {
      if (point.azimuth < min_azimuth || point.azimuth >= max_azimuth) continue;
      if (point.distance >= max_distance_) continue;

      const uint32_t bin_index =
        to_bin_index(point.azimuth, min_azimuth, horizontal_resolution, horizontal_bins);

      frequency_in_ring[bin_index]++;
      frequency_in_ring[bin_index] =
        std::min(frequency_in_ring[bin_index], 255);  // Ensure value is within uchar range

      frequency_image.at<uchar>(ring_id, bin_index) =
        static_cast<uchar>(frequency_in_ring[bin_index]);
    }
  }

  cv::Mat binary_image;
  cv::inRange(frequency_image, noise_threshold_, 255, binary_image);

  const int num_pixels = cv::countNonZero(frequency_image);
  const float num_filled_pixels =
    static_cast<float>(num_pixels) / static_cast<float>(vertical_bins * horizontal_bins);

  return 1.0f - num_filled_pixels;
}

}  // namespace autoware::pointcloud_preprocessor

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::pointcloud_preprocessor::RingOutlierFilterComponent)

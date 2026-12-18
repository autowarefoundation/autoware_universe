// Copyright 2023 Autoware Foundation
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

#include "lidar_marker_localizer.hpp"

#include <autoware/point_types/types.hpp>
#include <autoware/pointcloud_preprocessor/utility/memory.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <autoware_utils/ros/diagnostics_interface.hpp>
#include <rclcpp/qos.hpp>

#include <geometry_msgs/msg/vector3.hpp>

#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace autoware::lidar_marker_localizer
{

namespace
{
void validate_ring_parameters(const DetectionParam & param)
{
  constexpr int64_t max_ring_id = std::numeric_limits<uint16_t>::max();
  for (const auto & [name, value] :
       {std::pair<const char *, int64_t>{"ring_id_min", param.ring_id_min},
        std::pair<const char *, int64_t>{"ring_id_max", param.ring_id_max}}) {
    if (value < 0 || max_ring_id < value) {
      throw std::invalid_argument(
        std::string(name) + " (" + std::to_string(value) + ") must be in [0, " +
        std::to_string(max_ring_id) + "]");
    }
  }

  const std::string range = "[ring_id_min, ring_id_max] = [" + std::to_string(param.ring_id_min) +
                            ", " + std::to_string(param.ring_id_max) + "]";
  if (param.ring_id_max < param.ring_id_min) {
    throw std::invalid_argument("ring_id_min must not be greater than ring_id_max, but " + range);
  }

  // 255 meant all the rings before -1 did. Reject it so that an old configuration does not
  // silently use the ring 255 as the reference ring.
  if (param.reference_ring_number == 255) {
    throw std::invalid_argument(
      "reference_ring_number = 255 no longer means all the rings. Set " +
      std::to_string(all_rings_as_reference) + " to use all the rings in " + range);
  }

  // The marker y on a vertical surface is taken from the reference ring, so it must be in the
  // range unless all the rings are used (-1)
  if (
    param.reference_ring_number != all_rings_as_reference &&
    (param.reference_ring_number < param.ring_id_min ||
     param.ring_id_max < param.reference_ring_number)) {
    throw std::invalid_argument(
      "reference_ring_number (" + std::to_string(param.reference_ring_number) + ") must be in " +
      range + ", or " + std::to_string(all_rings_as_reference) + " to use all the rings");
  }

  // Each ring votes at most once for a bin, so a marker needs more rings than the threshold
  const int64_t ring_num = param.ring_id_max - param.ring_id_min + 1;
  if (ring_num <= param.vote_threshold_for_detect_marker) {
    throw std::invalid_argument(
      "The number of the rings in " + range + " (" + std::to_string(ring_num) +
      ") must be more than vote_threshold_for_detect_marker (" +
      std::to_string(param.vote_threshold_for_detect_marker) + ")");
  }
}
}  // namespace

CorrectionCheckResult check_correction(
  const geometry_msgs::msg::Pose & self_pose, const geometry_msgs::msg::Pose & new_self_pose,
  const double limit_x, const double limit_y)
{
  const double diff_x = new_self_pose.position.x - self_pose.position.x;
  const double diff_y = new_self_pose.position.y - self_pose.position.y;

  // rotate the correction on map by -yaw of self_pose into base_link
  const double yaw = autoware_utils::get_rpy(self_pose.orientation).z;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);
  const double diff_x_on_base_link = cos_yaw * diff_x + sin_yaw * diff_y;
  const double diff_y_on_base_link = -sin_yaw * diff_x + cos_yaw * diff_y;

  CorrectionCheckResult result{};
  result.distance = std::hypot(diff_x, diff_y);
  result.distance_x = std::abs(diff_x_on_base_link);
  result.distance_y = std::abs(diff_y_on_base_link);
  result.is_within_limit = result.distance_x < limit_x && result.distance_y < limit_y;
  return result;
}

LidarMarkerLocalizer::LidarMarkerLocalizer(const rclcpp::NodeOptions & node_options)
: Node("lidar_marker_localizer", node_options), is_activated_(false)
{
  using std::placeholders::_1;
  using std::placeholders::_2;

  param_.enable_read_all_target_ids = this->declare_parameter<bool>("enable_read_all_target_ids");
  param_.target_ids = this->declare_parameter<std::vector<std::string>>("target_ids");
  param_.queue_size_for_output_pose =
    this->declare_parameter<int64_t>("queue_size_for_output_pose");

  param_.marker_name = this->declare_parameter<std::string>("marker_name");
  param_.detection.road_surface_mode = this->declare_parameter<bool>("road_surface_mode");
  param_.detection.resolution = this->declare_parameter<double>("resolution");
  param_.detection.intensity_pattern =
    this->declare_parameter<std::vector<int64_t>>("intensity_pattern");
  param_.detection.match_intensity_difference_threshold =
    this->declare_parameter<int64_t>("match_intensity_difference_threshold");
  param_.detection.positive_match_num_threshold =
    this->declare_parameter<int64_t>("positive_match_num_threshold");
  param_.detection.negative_match_num_threshold =
    this->declare_parameter<int64_t>("negative_match_num_threshold");
  param_.detection.vote_threshold_for_detect_marker =
    this->declare_parameter<int64_t>("vote_threshold_for_detect_marker");
  param_.detection.max_average_intensity_threshold =
    this->declare_parameter<double>("max_average_intensity_threshold");
  param_.detection.marker_to_vehicle_offset_y =
    this->declare_parameter<double>("marker_to_vehicle_offset_y");
  param_.detection.marker_height_from_ground =
    this->declare_parameter<double>("marker_height_from_ground");
  param_.detection.ring_id_min = this->declare_parameter<int64_t>("ring_id_min");
  param_.detection.ring_id_max = this->declare_parameter<int64_t>("ring_id_max");
  param_.self_pose_timeout_sec = this->declare_parameter<double>("self_pose_timeout_sec");
  param_.self_pose_distance_tolerance_m =
    this->declare_parameter<double>("self_pose_distance_tolerance_m");
  param_.limit_distance_from_self_pose_to_nearest_marker =
    this->declare_parameter<double>("limit_distance_from_self_pose_to_nearest_marker");
  param_.limit_distance_from_self_pose_to_nearest_marker_y =
    this->declare_parameter<double>("limit_distance_from_self_pose_to_nearest_marker_y");
  param_.limit_distance_from_self_pose_to_marker_x =
    this->declare_parameter<double>("limit_distance_from_self_pose_to_marker_x");
  param_.limit_distance_from_self_pose_to_marker_y =
    this->declare_parameter<double>("limit_distance_from_self_pose_to_marker_y");
  param_.detection.reference_ring_number =
    this->declare_parameter<int64_t>("reference_ring_number");
  validate_ring_parameters(param_.detection);
  std::vector<double> base_covariance =
    this->declare_parameter<std::vector<double>>("base_covariance");
  for (std::size_t i = 0; i < base_covariance.size(); ++i) {
    param_.base_covariance[i] = base_covariance[i];
  }
  param_.enable_save_log = this->declare_parameter<bool>("enable_save_log");
  param_.save_file_directory_path =
    this->declare_parameter<std::string>("save_file_directory_path");
  param_.save_file_name = this->declare_parameter<std::string>("save_file_name");
  param_.save_frame_id = this->declare_parameter<std::string>("save_frame_id");
  param_.radius_for_extracting_marker_pointcloud =
    this->declare_parameter<double>("radius_for_extracting_marker_pointcloud");
  param_.queue_size_for_debug_pub_msg =
    this->declare_parameter<int64_t>("queue_size_for_debug_pub_msg");

  ekf_pose_buffer_ = std::make_unique<autoware::localization_util::SmartPoseBuffer>(
    this->get_logger(), param_.self_pose_timeout_sec, param_.self_pose_distance_tolerance_m);

  rclcpp::CallbackGroup::SharedPtr points_callback_group;
  points_callback_group = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto points_sub_opt = rclcpp::SubscriptionOptions();
  points_sub_opt.callback_group = points_callback_group;
  sub_points_ = this->create_subscription<PointCloud2>(
    "~/input/pointcloud", rclcpp::QoS(1).best_effort(),
    std::bind(&LidarMarkerLocalizer::points_callback, this, _1), points_sub_opt);

  rclcpp::CallbackGroup::SharedPtr self_pose_callback_group;
  self_pose_callback_group =
    this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto self_pose_sub_opt = rclcpp::SubscriptionOptions();
  self_pose_sub_opt.callback_group = self_pose_callback_group;
  sub_self_pose_ = this->create_subscription<PoseWithCovarianceStamped>(
    "~/input/ekf_pose", rclcpp::QoS(1),
    std::bind(&LidarMarkerLocalizer::self_pose_callback, this, _1), self_pose_sub_opt);
  sub_map_bin_ = this->create_subscription<HADMapBin>(
    "~/input/lanelet2_map", rclcpp::QoS(10).durability(rclcpp::DurabilityPolicy::TransientLocal),
    std::bind(&LidarMarkerLocalizer::map_bin_callback, this, _1));

  pub_base_link_pose_with_covariance_on_map_ = this->create_publisher<PoseWithCovarianceStamped>(
    "~/output/pose_with_covariance", param_.queue_size_for_output_pose);
  rclcpp::QoS qos_marker = rclcpp::QoS(rclcpp::KeepLast(param_.queue_size_for_debug_pub_msg));
  qos_marker.transient_local();
  qos_marker.reliable();
  pub_marker_mapped_ = this->create_publisher<MarkerArray>("~/debug/marker_mapped", qos_marker);
  pub_marker_detected_ = this->create_publisher<PoseArray>(
    "~/debug/marker_detected", param_.queue_size_for_debug_pub_msg);
  pub_debug_pose_with_covariance_ = this->create_publisher<PoseWithCovarianceStamped>(
    "~/debug/pose_with_covariance", param_.queue_size_for_debug_pub_msg);
  pub_marker_pointcloud_ = this->create_publisher<PointCloud2>(
    "~/debug/marker_pointcloud", param_.queue_size_for_debug_pub_msg);

  pub_center_intensity_grid = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "~/debug/center_intensity_grid", param_.queue_size_for_debug_pub_msg);
  pub_positive_grid = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "~/debug/positive_grid", param_.queue_size_for_debug_pub_msg);
  pub_negative_grid = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "~/debug/negative_grid", param_.queue_size_for_debug_pub_msg);
  pub_matched_grid = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "~/debug/matched_grid", param_.queue_size_for_debug_pub_msg);
  pub_vote_grid = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "~/debug/vote_grid", param_.queue_size_for_debug_pub_msg);

  service_trigger_node_ = this->create_service<SetBool>(
    "~/service/trigger_node_srv",
    std::bind(&LidarMarkerLocalizer::service_trigger_node, this, _1, _2),
    AUTOWARE_DEFAULT_SERVICES_QOS_PROFILE(), points_callback_group);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);

  diagnostics_interface_.reset(
    new autoware_utils::DiagnosticsInterface(this, "marker_detection_status"));
}

void LidarMarkerLocalizer::initialize_diagnostics()
{
  diagnostics_interface_->clear();
  diagnostics_interface_->add_key_value("is_received_map", false);
  diagnostics_interface_->add_key_value("is_received_self_pose", false);
  diagnostics_interface_->add_key_value("detect_marker_num", 0);
  diagnostics_interface_->add_key_value("distance_self_pose_to_nearest_marker", 0.0);
  diagnostics_interface_->add_key_value(
    "limit_distance_from_self_pose_to_nearest_marker",
    param_.limit_distance_from_self_pose_to_nearest_marker);
  diagnostics_interface_->add_key_value("distance_lanelet2_marker_to_detected_marker", 0.0);
  diagnostics_interface_->add_key_value("distance_lanelet2_marker_to_detected_marker_x", 0.0);
  diagnostics_interface_->add_key_value("distance_lanelet2_marker_to_detected_marker_y", 0.0);
  diagnostics_interface_->add_key_value(
    "limit_distance_from_lanelet2_marker_to_detected_marker_x",
    param_.limit_distance_from_self_pose_to_marker_x);
  diagnostics_interface_->add_key_value(
    "limit_distance_from_lanelet2_marker_to_detected_marker_y",
    param_.limit_distance_from_self_pose_to_marker_y);
}

void LidarMarkerLocalizer::map_bin_callback(const HADMapBin::ConstSharedPtr & map_bin_msg_ptr)
{
  if (param_.enable_read_all_target_ids) {
    landmark_manager_.parse_landmarks(map_bin_msg_ptr, param_.marker_name);
  } else {
    landmark_manager_.parse_landmarks(map_bin_msg_ptr, param_.marker_name, param_.target_ids);
  }
  const MarkerArray marker_msg = landmark_manager_.get_landmarks_as_marker_array_msg();
  pub_marker_mapped_->publish(marker_msg);
}

void LidarMarkerLocalizer::self_pose_callback(
  const PoseWithCovarianceStamped::ConstSharedPtr & self_pose_msg_ptr)
{
  // TODO(YamatoAndo)
  // if (!is_activated_) return;

  if (self_pose_msg_ptr->header.frame_id == "map") {
    ekf_pose_buffer_->push_back(self_pose_msg_ptr);
  } else {
    RCLCPP_ERROR_STREAM_THROTTLE(
      get_logger(), *this->get_clock(), 1000,
      "Received initial pose message with frame_id "
        << self_pose_msg_ptr->header.frame_id << ", but expected map. "
        << "Please check the frame_id in the input topic and ensure it is correct.");
  }
}

void LidarMarkerLocalizer::points_callback(const PointCloud2::ConstSharedPtr & points_msg_ptr)
{
  const auto sensor_ros_time = points_msg_ptr->header.stamp;

  initialize_diagnostics();

  main_process(points_msg_ptr);

  diagnostics_interface_->publish(sensor_ros_time);
}

void LidarMarkerLocalizer::main_process(const PointCloud2::ConstSharedPtr & points_msg_ptr)
{
  const builtin_interfaces::msg::Time sensor_ros_time = points_msg_ptr->header.stamp;

  // (0) Determine point cloud type
  const bool is_xyziradrt =
    autoware::pointcloud_preprocessor::utils::is_data_layout_compatible_with_point_xyziradrt(
      *points_msg_ptr);
  const bool is_xyzirc =
    autoware::pointcloud_preprocessor::utils::is_data_layout_compatible_with_point_xyzirc(
      *points_msg_ptr);

  if (!is_xyziradrt && !is_xyzirc) {
    RCLCPP_WARN_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Unknown point cloud type. Cannot process this point cloud.");
    return;
  }

  // (1) check if the map have be received
  const std::vector<landmark_manager::Landmark> map_landmarks = landmark_manager_.get_landmarks();
  const bool is_received_map = !map_landmarks.empty();
  diagnostics_interface_->add_key_value("is_received_map", is_received_map);
  if (!is_received_map) {
    std::stringstream message;
    message << "Not receive the landmark information. Please check if the vector map is being "
            << "published and if the landmark information is correctly specified.";
    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    diagnostics_interface_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return;
  }

  // (2) get Self Pose
  const std::optional<autoware::localization_util::SmartPoseBuffer::InterpolateResult>
    interpolate_result = ekf_pose_buffer_->interpolate(sensor_ros_time);

  const bool is_received_self_pose = interpolate_result != std::nullopt;
  diagnostics_interface_->add_key_value("is_received_self_pose", is_received_self_pose);
  if (!is_received_self_pose) {
    std::stringstream message;
    message << "Could not get self_pose. Please check if the self pose is being published and if "
            << "the timestamp of the self pose is correctly specified";
    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    diagnostics_interface_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return;
  }

  ekf_pose_buffer_->pop_old(sensor_ros_time);
  const Pose self_pose = interpolate_result.value().interpolated_pose.pose.pose;

  // (3) detect marker
  std::vector<landmark_manager::Landmark> detected_landmarks;
  if (is_xyziradrt) {
    detected_landmarks = detect_landmarks<autoware::point_types::PointXYZIRADRT>(points_msg_ptr);
  } else {
    detected_landmarks = detect_landmarks<autoware::point_types::PointXYZIRC>(points_msg_ptr);
  }

  const bool is_detected_marker = !detected_landmarks.empty();
  diagnostics_interface_->add_key_value("detect_marker_num", detected_landmarks.size());

  // (4) check distance to the nearest marker
  const landmark_manager::Landmark nearest_marker = get_nearest_landmark(self_pose, map_landmarks);
  const Pose nearest_marker_pose_on_base_link =
    autoware_utils::inverse_transform_pose(nearest_marker.pose, self_pose);

  const double distance_from_self_pose_to_nearest_marker =
    std::abs(nearest_marker_pose_on_base_link.position.x);
  diagnostics_interface_->add_key_value(
    "distance_self_pose_to_nearest_marker", distance_from_self_pose_to_nearest_marker);

  const double distance_from_self_pose_to_nearest_marker_y = std::abs(
    nearest_marker_pose_on_base_link.position.y - param_.detection.marker_to_vehicle_offset_y);
  diagnostics_interface_->add_key_value(
    "distance_from_self_pose_to_nearest_marker_y", distance_from_self_pose_to_nearest_marker_y);

  const bool is_exist_marker_within_self_pose =
    (distance_from_self_pose_to_nearest_marker <
     param_.limit_distance_from_self_pose_to_nearest_marker) &&
    (distance_from_self_pose_to_nearest_marker_y <
     param_.limit_distance_from_self_pose_to_nearest_marker_y);

  if (!is_detected_marker) {
    if (!is_exist_marker_within_self_pose) {
      std::stringstream message;
      message << "Could not detect marker, because the distance from self_pose to nearest_marker "
              << "is too far (" << distance_from_self_pose_to_nearest_marker << " [m]).";
      diagnostics_interface_->update_level_and_message(
        diagnostic_msgs::msg::DiagnosticStatus::OK, message.str());
    } else {
      std::stringstream message;
      message << "Could not detect marker, although the distance from self_pose to nearest_marker "
              << "is near (" << distance_from_self_pose_to_nearest_marker << " [m]).";
      RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
      diagnostics_interface_->update_level_and_message(
        diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    }
    return;
  }

  // for debug
  if (pub_marker_detected_->get_subscription_count() > 0) {
    PoseArray pose_array_msg;
    pose_array_msg.header.stamp = sensor_ros_time;
    pose_array_msg.header.frame_id = "map";
    for (const landmark_manager::Landmark & landmark : detected_landmarks) {
      const Pose detected_marker_on_map = autoware_utils::transform_pose(landmark.pose, self_pose);
      pose_array_msg.poses.push_back(detected_marker_on_map);
    }
    pub_marker_detected_->publish(pose_array_msg);
  }

  // (4) calculate diff pose
  const Pose new_self_pose =
    landmark_manager_.calculate_new_self_pose(detected_landmarks, self_pose, false);

  // The longitudinal and the lateral corrections are checked separately, so that a longer
  // longitudinal correction can be allowed than the lateral one.
  const CorrectionCheckResult correction = check_correction(
    self_pose, new_self_pose, param_.limit_distance_from_self_pose_to_marker_x,
    param_.limit_distance_from_self_pose_to_marker_y);

  diagnostics_interface_->add_key_value(
    "distance_lanelet2_marker_to_detected_marker", correction.distance);
  diagnostics_interface_->add_key_value(
    "distance_lanelet2_marker_to_detected_marker_x", correction.distance_x);
  diagnostics_interface_->add_key_value(
    "distance_lanelet2_marker_to_detected_marker_y", correction.distance_y);
  if (!correction.is_within_limit) {
    std::stringstream message;
    message << "The distance from lanelet2 to the detect marker is too far (x: "
            << correction.distance_x << " [m], y: " << correction.distance_y
            << " [m]). The limit is x: " << param_.limit_distance_from_self_pose_to_marker_x
            << " [m], y: " << param_.limit_distance_from_self_pose_to_marker_y << " [m].";
    RCLCPP_INFO_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, message.str());
    diagnostics_interface_->update_level_and_message(
      diagnostic_msgs::msg::DiagnosticStatus::WARN, message.str());
    return;
  }

  const landmark_manager::Landmark nearest_detected_landmark =
    get_nearest_landmark(self_pose, detected_landmarks);

  if (is_xyziradrt) {
    output_detected_marker<autoware::point_types::PointXYZIRADRT>(
      points_msg_ptr, nearest_detected_landmark.pose);
  } else {
    output_detected_marker<autoware::point_types::PointXYZIRC>(
      points_msg_ptr, nearest_detected_landmark.pose);
  }

  // (5) Apply diff pose to self pose
  // if z is needed to be corrected, set new_self_pose.position.z
  PoseWithCovarianceStamped result;
  result.header.stamp = sensor_ros_time;
  result.header.frame_id = "map";
  result.pose.pose.position.x = new_self_pose.position.x;
  result.pose.pose.position.y = new_self_pose.position.y;
  result.pose.pose.position.z = self_pose.position.z;
  result.pose.pose.orientation = self_pose.orientation;

  // set covariance
  const Eigen::Quaterniond map_to_base_link_quat = Eigen::Quaterniond(
    result.pose.pose.orientation.w, result.pose.pose.orientation.x, result.pose.pose.orientation.y,
    result.pose.pose.orientation.z);
  const Eigen::Matrix3d map_to_base_link_rotation =
    map_to_base_link_quat.normalized().toRotationMatrix();
  result.pose.covariance = rotate_covariance(param_.base_covariance, map_to_base_link_rotation);

  // z is not corrected and is just the EKF's own z, so make it uninformative
  // so that it is not fed back to the EKF as a confident measurement
  constexpr double z_stddev = 3.0;  // [m]
  constexpr size_t z_index = 2;
  for (size_t i = 0; i < 6; ++i) {
    result.pose.covariance[z_index * 6 + i] = 0.0;
    result.pose.covariance[i * 6 + z_index] = 0.0;
  }
  result.pose.covariance[z_index * 6 + z_index] = z_stddev * z_stddev;

  pub_base_link_pose_with_covariance_on_map_->publish(result);
  pub_debug_pose_with_covariance_->publish(result);
}

void LidarMarkerLocalizer::service_trigger_node(
  const SetBool::Request::SharedPtr req, SetBool::Response::SharedPtr res)
{
  is_activated_ = req->data;
  if (is_activated_) {
    ekf_pose_buffer_->clear();
  }
  res->success = true;
}

template <typename PointT>
std::vector<landmark_manager::Landmark> LidarMarkerLocalizer::detect_landmarks(
  const PointCloud2::ConstSharedPtr & points_msg_ptr)
{
  // TODO(YamatoAndo)
  // Transform sensor_frame to base_link
  pcl::PointCloud<PointT> points;
  pcl::fromROSMsg(*points_msg_ptr, points);

  DetectionResult result =
    lidar_marker_localizer::detect_landmarks(points, points_msg_ptr->header, param_.detection);

  if (result.status == DetectionStatus::no_points) {
    RCLCPP_WARN_STREAM_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "No points!");
    return {};
  }
  if (result.status == DetectionStatus::no_points_in_ring_range) {
    RCLCPP_WARN_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "No points in the configured ring range [" << param_.detection.ring_id_min << ", "
                                                 << param_.detection.ring_id_max << "]!");
    return {};
  }
  if (result.status == DetectionStatus::bin_num_too_small) {
    RCLCPP_WARN_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000, "bin_num is too small!");
    return {};
  }
  if (
    result.ring_num_with_points <=
    static_cast<size_t>(param_.detection.vote_threshold_for_detect_marker)) {
    RCLCPP_WARN_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "No marker can be detected because only "
        << result.ring_num_with_points
        << " rings have points, which is not more than vote_threshold_for_detect_marker ("
        << param_.detection.vote_threshold_for_detect_marker << ")");
  }
  if (result.skipped_marker_num_without_reference_ring > 0) {
    RCLCPP_WARN_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Skipped " << result.skipped_marker_num_without_reference_ring
                 << " markers because the reference ring (reference_ring_number = "
                 << param_.detection.reference_ring_number
                 << ") has no point at them. Check that the reference ring is in the input "
                    "point cloud, e.g. in the range of the ring filter before this node");
  }
  if (result.skipped_window_num_by_high_average_intensity > 0) {
    RCLCPP_DEBUG_STREAM_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Skipped the pattern matching at " << result.skipped_window_num_by_high_average_intensity
                                         << " windows because their average intensity is not "
                                            "less than max_average_intensity_threshold ("
                                         << param_.detection.max_average_intensity_threshold
                                         << ")");
  }

  pub_center_intensity_grid->publish(result.center_intensity_grid);
  pub_positive_grid->publish(result.positive_grid);
  pub_negative_grid->publish(result.negative_grid);
  pub_matched_grid->publish(result.matched_grid);
  pub_vote_grid->publish(result.vote_grid);

  return result.landmarks;
}

landmark_manager::Landmark LidarMarkerLocalizer::get_nearest_landmark(
  const geometry_msgs::msg::Pose & self_pose,
  const std::vector<landmark_manager::Landmark> & landmarks) const
{
  landmark_manager::Landmark nearest_landmark;
  double min_distance = std::numeric_limits<double>::max();

  for (const auto & landmark : landmarks) {
    const double curr_distance =
      autoware_utils::calc_distance3d(landmark.pose.position, self_pose.position);

    if (curr_distance > min_distance) {
      continue;
    }

    min_distance = curr_distance;
    nearest_landmark = landmark;
  }
  return nearest_landmark;
}

std::array<double, 36> LidarMarkerLocalizer::rotate_covariance(
  const std::array<double, 36> & src_covariance, const Eigen::Matrix3d & rotation) const
{
  std::array<double, 36> ret_covariance = src_covariance;

  Eigen::Matrix3d src_cov;
  src_cov << src_covariance[0], src_covariance[1], src_covariance[2], src_covariance[6],
    src_covariance[7], src_covariance[8], src_covariance[12], src_covariance[13],
    src_covariance[14];

  Eigen::Matrix3d ret_cov;
  ret_cov = rotation * src_cov * rotation.transpose();

  for (Eigen::Index i = 0; i < 3; ++i) {
    ret_covariance[i] = ret_cov(0, i);
    ret_covariance[i + 6] = ret_cov(1, i);
    ret_covariance[i + 12] = ret_cov(2, i);
  }

  return ret_covariance;
}

template <typename PointT>
void LidarMarkerLocalizer::output_detected_marker(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & points_msg_ptr, const Pose marker_pose)
{
  // skip the conversion of the whole pointcloud when nobody uses the output
  const bool has_subscriber = pub_marker_pointcloud_->get_subscription_count() > 0;
  if (!has_subscriber && !param_.enable_save_log) {
    return;
  }

  // convert from ROSMsg to PCL
  pcl::PointCloud<PointT> points;
  pcl::fromROSMsg(*points_msg_ptr, points);

  pcl::PointCloud<pcl::PointXYZI> marker_points;
  std::vector<uint16_t> ring_ids;

  // extract marker pointcloud
  for (const auto & point : points.points) {
    const double dx = point.x - marker_pose.position.x;
    // road surface markers are extracted on the x-z plane, wall markers on the x-y plane
    const double distance = param_.detection.road_surface_mode
                              ? std::hypot(dx, point.z - marker_pose.position.z)
                              : std::hypot(dx, point.y - marker_pose.position.y);
    if (distance < param_.radius_for_extracting_marker_pointcloud) {
      pcl::PointXYZI xyzi;
      xyzi.x = point.x;
      xyzi.y = point.y;
      xyzi.z = point.z;
      xyzi.intensity = point.intensity;
      marker_points.push_back(xyzi);

      ring_ids.push_back(get_ring_id(point));
    }
  }

  // transform input_frame to save_frame_id
  // the order of points is kept, so ring_ids still corresponds to each point
  pcl::PointCloud<pcl::PointXYZI> marker_points_save_frame;
  if (!transform_marker_pointcloud(
        param_.save_frame_id, points_msg_ptr->header.frame_id, marker_points,
        marker_points_save_frame)) {
    // do not output points labeled with a frame they are not in
    return;
  }

  // visualize for debug
  if (has_subscriber) {
    PointCloud2 viz_pointcloud_msg;
    pcl::toROSMsg(marker_points_save_frame, viz_pointcloud_msg);
    viz_pointcloud_msg.header = points_msg_ptr->header;
    viz_pointcloud_msg.header.frame_id = param_.save_frame_id;
    pub_marker_pointcloud_->publish(viz_pointcloud_msg);
  }

  if (param_.enable_save_log) {
    save_detected_marker_csv(marker_points_save_frame, ring_ids, points_msg_ptr->header.stamp);
  }
}

void LidarMarkerLocalizer::save_detected_marker_csv(
  const pcl::PointCloud<pcl::PointXYZI> & marker_points, const std::vector<uint16_t> & ring_ids,
  const builtin_interfaces::msg::Time & stamp) const
{
  // to csv format
  std::stringstream log_message;
  size_t i = 0;
  log_message << "point.position.x,point.position.y,point.position.z,point.intensity,point.ring"
              << std::endl;
  for (const auto & point : marker_points.points) {
    log_message << point.x;
    log_message << "," << point.y;
    log_message << "," << point.z;
    log_message << "," << point.intensity;
    log_message << "," << ring_ids.at(i++);
    log_message << std::endl;
  }

  // create file name
  const double times_seconds = rclcpp::Time(stamp).seconds();
  double time_integer_tmp = 0.0;
  double time_decimal = std::modf(times_seconds, &time_integer_tmp);
  auto time_integer = static_cast<int64_t>(time_integer_tmp);
  struct tm * time_info{};
  time_info = std::localtime(&time_integer);
  std::stringstream file_name;
  file_name << param_.save_file_name << std::put_time(time_info, "%Y%m%d-%H%M%S") << "-"
            << std::setw(3) << std::setfill('0') << static_cast<int>((time_decimal) * 1000)
            << ".csv";

  // write log_message to file
  std::filesystem::path save_file_directory_path = param_.save_file_directory_path;
  std::filesystem::create_directories(save_file_directory_path);
  std::ofstream csv_file(save_file_directory_path.append(file_name.str()));
  csv_file << log_message.str();
  csv_file.close();
}

// Transform pointcloud from source_frame to target_frame
bool LidarMarkerLocalizer::transform_marker_pointcloud(
  const std::string & target_frame, const std::string & source_frame,
  const pcl::PointCloud<pcl::PointXYZI> & input, pcl::PointCloud<pcl::PointXYZI> & output)
{
  if (target_frame == source_frame || input.empty()) {
    output = input;
    return true;
  }

  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePointZero);
  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000, "Please publish TF %s to %s: %s",
      source_frame.c_str(), target_frame.c_str(), ex.what());
    return false;
  }

  const Eigen::Matrix4f source_to_target_matrix =
    tf2::transformToEigen(transform).matrix().cast<float>();
  pcl::transformPointCloud(input, output, source_to_target_matrix);
  return true;
}

// Explicit instantiation
template std::vector<landmark_manager::Landmark> LidarMarkerLocalizer::detect_landmarks<
  autoware::point_types::PointXYZIRC>(const PointCloud2::ConstSharedPtr &);
template std::vector<landmark_manager::Landmark> LidarMarkerLocalizer::detect_landmarks<
  autoware::point_types::PointXYZIRADRT>(const PointCloud2::ConstSharedPtr &);
template void LidarMarkerLocalizer::output_detected_marker<autoware::point_types::PointXYZIRC>(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr &, const Pose);
template void LidarMarkerLocalizer::output_detected_marker<autoware::point_types::PointXYZIRADRT>(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr &, const Pose);

}  // namespace autoware::lidar_marker_localizer

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::lidar_marker_localizer::LidarMarkerLocalizer)

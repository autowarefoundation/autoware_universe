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

#ifndef LIDAR_MARKER_LOCALIZER_HPP_
#define LIDAR_MARKER_LOCALIZER_HPP_

#include "autoware/localization_util/smart_pose_buffer.hpp"
#include "autoware/qos_utils/qos_compatibility.hpp"
#include "marker_detector.hpp"

#include <autoware/landmark_manager/landmark_manager.hpp>
#include <autoware_utils/ros/diagnostics_interface.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <autoware_map_msgs/msg/lanelet_map_bin.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <pcl/common/transforms.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace autoware::lidar_marker_localizer
{

// The correction of the self pose by the markers in the map, i.e. the difference from self_pose to
// the new self pose, on base_link of self_pose (x: longitudinal, y: lateral).
struct CorrectionCheckResult
{
  double distance;    // the norm of the xy correction on map [m]
  double distance_x;  // the absolute longitudinal correction [m]
  double distance_y;  // the absolute lateral correction [m]
  // true if distance_x < limit_x and distance_y < limit_y
  bool is_within_limit;
};

CorrectionCheckResult check_correction(
  const geometry_msgs::msg::Pose & self_pose, const geometry_msgs::msg::Pose & new_self_pose,
  const double limit_x, const double limit_y);

class LidarMarkerLocalizer : public rclcpp::Node
{
  using HADMapBin = autoware_map_msgs::msg::LaneletMapBin;
  using MarkerArray = visualization_msgs::msg::MarkerArray;
  using Pose = geometry_msgs::msg::Pose;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using PoseWithCovarianceStamped = geometry_msgs::msg::PoseWithCovarianceStamped;
  using PoseArray = geometry_msgs::msg::PoseArray;
  using TransformStamped = geometry_msgs::msg::TransformStamped;
  using Vector3 = geometry_msgs::msg::Vector3;
  using PointCloud2 = sensor_msgs::msg::PointCloud2;
  using SetBool = std_srvs::srv::SetBool;
  using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;

  struct Param
  {
    bool enable_read_all_target_ids;
    std::vector<std::string> target_ids;
    int64_t queue_size_for_output_pose;

    std::string marker_name;

    // for marker detection algorithm
    DetectionParam detection;

    double self_pose_timeout_sec;
    double self_pose_distance_tolerance_m;

    double limit_distance_from_self_pose_to_nearest_marker;
    double limit_distance_from_self_pose_to_nearest_marker_y;
    double limit_distance_from_self_pose_to_marker_x;
    double limit_distance_from_self_pose_to_marker_y;
    std::array<double, 36> base_covariance;

    bool enable_save_log;
    std::string save_file_directory_path;
    std::string save_file_name;
    std::string save_frame_id;
    double radius_for_extracting_marker_pointcloud;
    int64_t queue_size_for_debug_pub_msg;
  };

public:
  explicit LidarMarkerLocalizer(const rclcpp::NodeOptions & node_options);

private:
  void self_pose_callback(const PoseWithCovarianceStamped::ConstSharedPtr & self_pose_msg_ptr);
  void points_callback(const PointCloud2::ConstSharedPtr & points_msg_ptr);
  void map_bin_callback(const HADMapBin::ConstSharedPtr & map_bin_msg_ptr);
  void service_trigger_node(
    const SetBool::Request::SharedPtr req, SetBool::Response::SharedPtr res);

  void initialize_diagnostics();
  void main_process(const PointCloud2::ConstSharedPtr & points_msg_ptr);
  template <typename PointType>
  std::vector<landmark_manager::Landmark> detect_landmarks(
    const PointCloud2::ConstSharedPtr & points_msg_ptr);
  landmark_manager::Landmark get_nearest_landmark(
    const geometry_msgs::msg::Pose & self_pose,
    const std::vector<landmark_manager::Landmark> & landmarks) const;
  std::array<double, 36> rotate_covariance(
    const std::array<double, 36> & src_covariance, const Eigen::Matrix3d & rotation) const;
  template <typename PointT>
  void output_detected_marker(
    const PointCloud2::ConstSharedPtr & points_msg_ptr, const Pose marker_pose);
  void save_detected_marker_csv(
    const pcl::PointCloud<pcl::PointXYZI> & marker_points, const std::vector<uint16_t> & ring_ids,
    const builtin_interfaces::msg::Time & stamp) const;

  bool transform_marker_pointcloud(
    const std::string & target_frame, const std::string & source_frame,
    const pcl::PointCloud<pcl::PointXYZI> & input, pcl::PointCloud<pcl::PointXYZI> & output);

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  rclcpp::Subscription<PointCloud2>::SharedPtr sub_points_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr sub_self_pose_;
  rclcpp::Subscription<HADMapBin>::SharedPtr sub_map_bin_;

  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr
    pub_base_link_pose_with_covariance_on_map_;
  rclcpp::Service<SetBool>::SharedPtr service_trigger_node_;
  rclcpp::Publisher<MarkerArray>::SharedPtr pub_marker_mapped_;
  rclcpp::Publisher<PoseArray>::SharedPtr pub_marker_detected_;
  rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pub_debug_pose_with_covariance_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_marker_pointcloud_;

  std::shared_ptr<autoware_utils::DiagnosticsInterface> diagnostics_interface_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_center_intensity_grid;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_positive_grid;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_negative_grid;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_matched_grid;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_vote_grid;

  Param param_;
  bool is_activated_;
  std::unique_ptr<autoware::localization_util::SmartPoseBuffer> ekf_pose_buffer_;

  landmark_manager::LandmarkManager landmark_manager_;
};

}  // namespace autoware::lidar_marker_localizer

#endif  // LIDAR_MARKER_LOCALIZER_HPP_

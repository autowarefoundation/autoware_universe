// Copyright 2025 Tier IV, Inc.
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

#include "autoware/planning_evaluator/planning_evaluator_node.hpp"

#include "autoware/planning_evaluator/metrics/metric.hpp"
#include "autoware/planning_evaluator/metrics/output_metric.hpp"

#include <autoware/lanelet2_utils/geometry.hpp>
#include <autoware/lanelet2_utils/nn_search.hpp>
#include <autoware_utils/geometry/geometry.hpp>
#include <nlohmann/json.hpp>

#include <diagnostic_msgs/msg/detail/diagnostic_status__struct.hpp>

#include "boost/lexical_cast.hpp"

#include <rclcpp/version.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace planning_diagnostics
{
PlanningEvaluatorNode::PlanningEvaluatorNode(const rclcpp::NodeOptions & node_options)
: Node("planning_evaluator", node_options),
  vehicle_info_(autoware::vehicle_info_utils::VehicleInfoUtils(*this).getVehicleInfo())
{
  // ros2
  using std::placeholders::_1;
  tf_buffer_ = std::make_unique<autoware::agnocast_wrapper::Buffer>(this->get_clock());
  transform_listener_ =
    std::make_shared<autoware::agnocast_wrapper::TransformListener>(*tf_buffer_, *this);

  // Timer callback to publish evaluator diagnostics
  using namespace std::literals::chrono_literals;
  timer_ = autoware::agnocast_wrapper::create_timer(
    this, get_clock(), 100ms, std::bind(&PlanningEvaluatorNode::onTimer, this));

  // Parameters for metrics_calculator
  metrics_calculator_.setVehicleInfo(vehicle_info_);
  obstacle_metrics_calculator_.setVehicleInfo(vehicle_info_);
  metrics_calculator_.parameters.trajectory.min_point_dist_m =
    declare_parameter<double>("trajectory.min_point_dist_m");
  metrics_calculator_.parameters.trajectory.lookahead.max_dist_m =
    declare_parameter<double>("trajectory.lookahead.max_dist_m");
  metrics_calculator_.parameters.trajectory.lookahead.max_time_s =
    declare_parameter<double>("trajectory.lookahead.max_time_s");
  metrics_calculator_.parameters.trajectory.evaluation_time_s =
    declare_parameter<double>("trajectory.evaluation_time_s");

  // Parameters for obstacle_metrics_calculator
  obstacle_metrics_calculator_.parameters.worst_only =
    declare_parameter<bool>("obstacle.worst_only");
  obstacle_metrics_calculator_.parameters.use_ego_traj_vel =
    declare_parameter<bool>("obstacle.use_ego_traj_vel");
  obstacle_metrics_calculator_.parameters.collision_thr_m =
    declare_parameter<double>("obstacle.collision_thr_m");
  obstacle_metrics_calculator_.parameters.stop_velocity_mps =
    declare_parameter<double>("obstacle.stop_velocity_mps");
  obstacle_metrics_calculator_.parameters.min_time_interval_s =
    declare_parameter<double>("obstacle.min_time_interval_s");
  obstacle_metrics_calculator_.parameters.min_spatial_interval_m =
    declare_parameter<double>("obstacle.min_spatial_interval_m");
  auto & max_step = obstacle_metrics_calculator_.parameters.max_relative_displacement_m;
  max_step = declare_parameter<double>("obstacle.max_relative_displacement_m", max_step);
  if (!std::isfinite(max_step) || max_step <= 0.0) {
    throw std::invalid_argument("obstacle.max_relative_displacement_m must be finite and positive");
  }

  obstacle_metrics_calculator_.parameters.limit_min_accel =
    declare_parameter<double>("limit.min_acc");  // get from common.param.yaml

  // Parameters for metrics_accumulator
  metrics_accumulator_.planning_factor_accumulator.parameters.time_count_threshold_s =
    declare_parameter<double>("stop_decision.time_count_threshold_s");
  metrics_accumulator_.planning_factor_accumulator.parameters.dist_count_threshold_m =
    declare_parameter<double>("stop_decision.dist_count_threshold_m");
  metrics_accumulator_.planning_factor_accumulator.parameters.abnormal_deceleration_threshold_mps2 =
    declare_parameter<double>("stop_decision.abnormal_deceleration_threshold_mps2");

  const auto initial_span_duration_s = declare_parameter<double>("initial_span_duration_s");
  metrics_accumulator_.planning_factor_accumulator.parameters.initial_span_duration_s =
    initial_span_duration_s;
  metrics_accumulator_.trajectory_validation_accumulator.parameters.initial_span_duration_s =
    initial_span_duration_s;

  metrics_accumulator_.steer_accumulator.parameters.window_duration_s =
    declare_parameter<double>("steer_change_count.window_duration_s");
  metrics_accumulator_.steer_accumulator.parameters.steer_rate_margin =
    declare_parameter<double>("steer_change_count.steer_rate_margin");

  metrics_accumulator_.blinker_accumulator.parameters.window_duration_s =
    declare_parameter<double>("blinker_change_count.window_duration_s");

  metrics_accumulator_.trajectory_validation_accumulator.parameters.count_other_than_safe_as_error =
    declare_parameter<bool>("trajectory_validation.count_other_than_safe_as_error", false);

  // Parameters for node
  output_metrics_ = declare_parameter<bool>("output_metrics");
  ego_frame_str_ = declare_parameter<std::string>("ego_frame");

  // List of metrics to publish and to output
  for (const std::string & metric_name :
       declare_parameter<std::vector<std::string>>("metrics_for_publish")) {
    Metric metric = str_to_metric.at(metric_name);
    metrics_for_publish_.insert(metric);

    // Set obstacle metrics need flag
    obstacle_metrics_calculator_.setMetricNeed(metric, true);
  }

  for (const std::string & metric_name :
       declare_parameter<std::vector<std::string>>("metrics_for_output")) {
    OutputMetric output_metric = str_to_output_metric.at(metric_name);
    metrics_for_output_.insert(output_metric);
  }

  // Subscribers of planning_factors for stop decision
  std::vector<std::string> stop_decision_modules_list =
    declare_parameter<std::vector<std::string>>("stop_decision.module_list");
  stop_decision_modules_ = std::unordered_set<std::string>(
    stop_decision_modules_list.begin(), stop_decision_modules_list.end());

  const std::string topic_prefix = declare_parameter<std::string>("stop_decision.topic_prefix");
  for (const auto & module_name : stop_decision_modules_) {
    planning_factors_sub_.emplace(
      module_name,
      autoware::agnocast_wrapper::polling::create_polling_subscriber<PlanningFactorArray>(
        this, topic_prefix + module_name));
  }

  // Publisher
  metrics_pub_ = create_publisher<MetricArrayMsg>("~/metrics", 1);
  processing_time_pub_ = this->create_publisher<autoware_internal_debug_msgs::msg::Float64Stamped>(
    "~/debug/processing_time_ms", 1);
}

PlanningEvaluatorNode::~PlanningEvaluatorNode()
{
  if (!output_metrics_) {
    return;
  }

  try {
    // generate json data
    using json = nlohmann::json;
    json output_json;
    for (OutputMetric metric : metrics_for_output_) {
      const json j = metrics_accumulator_.getOutputJson(metric);
      if (j.empty()) {
        continue;
      }
      const std::string base_name = output_metric_to_str.at(metric) + "/";
      for (const auto & item : j.items()) {
        output_json[base_name + item.key()] = item.value();
      }
    }

    // get output folder
    // Humble and Jazzy have only get_logging_directory(). Lyrical has only get_log_directory().
    // Remove the #else branch when Autoware drops Jazzy support.
#if RCLCPP_VERSION_GTE(29, 0, 0)
    const std::string output_folder_str =
      rclcpp::get_log_directory().string() + "/autoware_metrics";
#else
    const std::string output_folder_str =
      rclcpp::get_logging_directory().string() + "/autoware_metrics";
#endif
    if (!std::filesystem::exists(output_folder_str)) {
      if (!std::filesystem::create_directories(output_folder_str)) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to create directories: %s", output_folder_str.c_str());
        return;
      }
    }

    // get time stamp
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm * local_time = std::localtime(&now_time_t);
    std::ostringstream oss;
    oss << std::put_time(local_time, "%Y-%m-%d-%H-%M-%S");
    std::string cur_time_str = oss.str();

    // Write metrics .json to file
    const std::string output_file_str =
      output_folder_str + "/autoware_planning_evaluator-" + cur_time_str + ".json";
    std::ofstream f(output_file_str);
    if (f.is_open()) {
      f << output_json.dump(4);
      f.close();
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", output_file_str.c_str());
    }
  } catch (const std::exception & e) {
    std::cerr << "Exception in PlanningEvaluatorNode destructor: " << e.what() << std::endl;
  } catch (...) {
    std::cerr << "Unknown exception in PlanningEvaluatorNode destructor" << std::endl;
  }
}

void PlanningEvaluatorNode::getRouteData()
{
  // route
  {
    const auto msg = route_subscriber_->take_data();
    if (msg) {
      if (msg->segments.empty()) {
        RCLCPP_ERROR(get_logger(), "input route is empty. ignored");
      } else {
        route_handler_.setRoute(*msg);
      }
    }
  }

  // map
  {
    const auto msg = vector_map_subscriber_->take_data();
    if (msg) {
      route_handler_.setMap(*msg);
    }
  }
}

void PlanningEvaluatorNode::AddLaneletMetricMsg(const std::shared_ptr<const Odometry> ego_state_ptr)
{
  const auto & ego_pose = ego_state_ptr->pose.pose;
  const auto current_lanelets = [&]() {
    lanelet::ConstLanelet closest_route_lanelet;
    route_handler_.getClosestLaneletWithinRoute(ego_pose, &closest_route_lanelet);
    const auto shoulder_lanelets = route_handler_.getShoulderLaneletsAtPose(ego_pose);
    lanelet::ConstLanelets closest_lanelets{closest_route_lanelet};
    closest_lanelets.insert(
      closest_lanelets.end(), shoulder_lanelets.begin(), shoulder_lanelets.end());
    return closest_lanelets;
  }();
  const auto arc_coordinates =
    autoware::experimental::lanelet2_utils::get_arc_coordinates(current_lanelets, ego_pose);
  const auto current_lane_opt =
    autoware::experimental::lanelet2_utils::get_closest_lanelet(current_lanelets, ego_pose);
  if (!current_lane_opt) {
    return;
  }
  const auto & current_lane = current_lane_opt.value();

  // push_back lanelet info to MetricArrayMsg
  const std::string base_name = "ego_lane_info/";
  MetricMsg metric_msg;

  {
    metric_msg.name = base_name + "lane_id";
    metric_msg.value = std::to_string(current_lane.id());
    metrics_msg_.metric_array.push_back(metric_msg);
  }

  {
    metric_msg.name = base_name + "s";
    metric_msg.value = std::to_string(arc_coordinates.length);
    metrics_msg_.metric_array.push_back(metric_msg);
  }

  {
    metric_msg.name = base_name + "t";
    metric_msg.value = std::to_string(arc_coordinates.distance);
    metrics_msg_.metric_array.push_back(metric_msg);
  }
  return;
}

void PlanningEvaluatorNode::AddKinematicStateMetricMsg(
  const AccelWithCovarianceStamped & accel_stamped,
  const std::shared_ptr<const Odometry> ego_state_ptr)
{
  const std::string base_name = "kinematic_state/";
  MetricMsg metric_msg;

  metric_msg.name = base_name + "vel";
  metric_msg.value = std::to_string(ego_state_ptr->twist.twist.linear.x);
  metrics_msg_.metric_array.push_back(metric_msg);

  metric_msg.name = base_name + "acc";
  const auto & acc = accel_stamped.accel.accel.linear.x;
  metric_msg.value = std::to_string(acc);
  metrics_msg_.metric_array.push_back(metric_msg);

  const auto jerk = [&]() {
    if (!prev_acc_stamped_.has_value()) {
      prev_acc_stamped_ = accel_stamped;
      return 0.0;
    }
    const auto t = static_cast<double>(accel_stamped.header.stamp.sec) +
                   static_cast<double>(accel_stamped.header.stamp.nanosec) * 1e-9;
    const auto prev_t = static_cast<double>(prev_acc_stamped_.value().header.stamp.sec) +
                        static_cast<double>(prev_acc_stamped_.value().header.stamp.nanosec) * 1e-9;
    const auto dt = t - prev_t;
    if (dt < std::numeric_limits<double>::epsilon()) return 0.0;

    const auto prev_acc = prev_acc_stamped_.value().accel.accel.linear.x;
    prev_acc_stamped_ = accel_stamped;
    return (acc - prev_acc) / dt;
  }();
  metric_msg.name = base_name + "jerk";
  metric_msg.value = std::to_string(jerk);
  metrics_msg_.metric_array.push_back(metric_msg);
  return;
}

void PlanningEvaluatorNode::AddObstacleMsg(
  const Metric & metric, const Accumulator<double> & metric_stat, const std::string & object_name)
{
  const std::string base_name = metric_to_str.at(metric) + "/";
  MetricMsg metric_msg;
  {
    metric_msg.name = base_name + object_name;
    // Accumulator::min() starts at the largest finite double and cannot represent +inf.
    const double value = metric == Metric::obstacle_drac ? metric_stat.max() : metric_stat.min();
    metric_msg.value = boost::lexical_cast<decltype(metric_msg.value)>(value);
    metrics_msg_.metric_array.push_back(metric_msg);
  }
}

void PlanningEvaluatorNode::AddMetricMsg(
  const Metric & metric, const Accumulator<double> & metric_stat)
{
  const std::string base_name = metric_to_str.at(metric) + "/";
  MetricMsg metric_msg;
  {
    metric_msg.name = base_name + "min";
    metric_msg.value = boost::lexical_cast<decltype(metric_msg.value)>(metric_stat.min());
    metrics_msg_.metric_array.push_back(metric_msg);
  }

  {
    metric_msg.name = base_name + "max";
    metric_msg.value = boost::lexical_cast<decltype(metric_msg.value)>(metric_stat.max());
    metrics_msg_.metric_array.push_back(metric_msg);
  }

  {
    metric_msg.name = base_name + "mean";
    metric_msg.value = boost::lexical_cast<decltype(metric_msg.value)>(metric_stat.mean());
    metrics_msg_.metric_array.push_back(metric_msg);
  }

  return;
}

void PlanningEvaluatorNode::onTimer()
{
  autoware_utils::StopWatch<std::chrono::milliseconds> stop_watch;

  const auto ego_state_ptr = odometry_sub_->take_data();
  onOdometry(ego_state_ptr);
  {
    const auto objects_msg = objects_sub_->take_data();
    onObjects(objects_msg);
  }

  {
    const auto ref_traj_msg = ref_sub_->take_data();
    onReferenceTrajectory(ref_traj_msg);
  }

  {
    const auto traj_msg = traj_sub_->take_data();
    onTrajectory(traj_msg, ego_state_ptr);
  }
  {
    const auto modified_goal_msg = modified_goal_sub_->take_data();
    onModifiedGoal(modified_goal_msg, ego_state_ptr);
  }
  {
    const auto steering_msg = steering_sub_->take_data();
    onSteering(steering_msg);
  }
  {
    const auto blinker_msg = blinker_sub_->take_data();
    onBlinker(blinker_msg);
  }
  {
    for (auto & [module_name, planning_factor_sub_] : planning_factors_sub_) {
      const auto planning_factors = planning_factor_sub_->take_data();
      onPlanningFactors(planning_factors, module_name);
    }
  }
  {
    const auto reports = validation_reports_sub_->take_data();
    onValidationReports(reports);
  }
  // Publish metrics
  auto metrics_out = ALLOCATE_OUTPUT_MESSAGE_UNIQUE(metrics_pub_);
  *metrics_out = metrics_msg_;
  metrics_out->stamp = now();
  metrics_pub_->publish(std::move(metrics_out));
  metrics_msg_ = MetricArrayMsg{};

  // Publish ProcessingTime
  auto processing_time_msg = ALLOCATE_OUTPUT_MESSAGE_UNIQUE(processing_time_pub_);
  processing_time_msg->stamp = get_clock()->now();
  processing_time_msg->data = stop_watch.toc();
  processing_time_pub_->publish(std::move(processing_time_msg));
}

void PlanningEvaluatorNode::onTrajectory(
  const std::shared_ptr<const Trajectory> traj_msg,
  const std::shared_ptr<const Odometry> ego_state_ptr)
{
  if (!ego_state_ptr || !traj_msg) {
    return;
  }

  // Calculate planning trajectory metrics
  const auto trajectory_start = now();

  for (Metric metric : metrics_for_publish_) {
    const auto metric_stat = metrics_calculator_.calculate(Metric(metric), *traj_msg);
    if (!metric_stat || metric_stat->count() <= 0) {
      continue;
    }
    AddMetricMsg(metric, *metric_stat);
    if (output_metrics_) {
      const OutputMetric output_metric = str_to_output_metric.at(metric_to_str.at(metric));
      metrics_accumulator_.accumulate(output_metric, *metric_stat);
    }
  }

  metrics_calculator_.setPreviousTrajectory(*traj_msg);
  const auto runtime_trajectory = (now() - trajectory_start).seconds();
  RCLCPP_DEBUG(
    get_logger(), "Planning evaluation calculation time: %2.2f ms", runtime_trajectory * 1e3);

  // Calculate obstacle metrics
  const auto obstacle_start = now();

  obstacle_metrics_calculator_.setTrajectory(*traj_msg);
  obstacle_metrics_calculator_.calculateMetrics();

  for (const auto & metric : obstacle_metrics_calculator_.obstacle_metric_types) {
    std::vector<std::pair<std::string, Accumulator<double>>> metrics_pre_object =
      obstacle_metrics_calculator_.getMetric(metric);
    if (metrics_pre_object.empty()) {
      continue;
    }

    for (const auto & [obj_id, metric_stat] : metrics_pre_object) {
      AddObstacleMsg(metric, metric_stat, obj_id);
      if (output_metrics_ && obj_id == "worst") {
        const OutputMetric output_metric = str_to_output_metric.at(metric_to_str.at(metric));
        metrics_accumulator_.accumulate(output_metric, metric_stat);
      }
    }
  }

  obstacle_metrics_calculator_.clearData();

  const auto runtime_obstacle = (now() - obstacle_start).seconds();
  RCLCPP_DEBUG(
    get_logger(), "Planning evaluation obstacle metrics calculation time: %2.2f ms",
    runtime_obstacle * 1e3);
}

void PlanningEvaluatorNode::onModifiedGoal(
  const std::shared_ptr<const PoseWithUuidStamped> modified_goal_msg,
  const std::shared_ptr<const Odometry> ego_state_ptr)
{
  if (!modified_goal_msg || !ego_state_ptr) {
    return;
  }
  const auto start = now();
  const auto is_ego_stopped_near_goal =
    std::abs(ego_state_ptr->twist.twist.linear.x) < 0.001 &&
    autoware_utils::calc_distance2d(
      ego_state_ptr->pose.pose.position, modified_goal_msg->pose.position) < 3.0;

  for (Metric metric : metrics_for_publish_) {
    const auto metric_stat = metrics_calculator_.calculate(
      Metric(metric), modified_goal_msg->pose, ego_state_ptr->pose.pose);
    if (!metric_stat || metric_stat->count() <= 0) {
      continue;
    }
    AddMetricMsg(metric, *metric_stat);
    if (output_metrics_ && is_ego_stopped_near_goal) {  // only record when ego stop close to the
                                                        // target in 3m
      const OutputMetric output_metric = str_to_output_metric.at(metric_to_str.at(metric));
      metrics_accumulator_.accumulate(output_metric, *metric_stat);
    }
  }
  const auto runtime = (now() - start).seconds();
  RCLCPP_DEBUG(
    get_logger(), "Planning evaluation modified goal deviation calculation time: %2.2f ms",
    runtime * 1e3);
}

void PlanningEvaluatorNode::onOdometry(const std::shared_ptr<const Odometry> odometry_msg)
{
  if (!odometry_msg) return;
  metrics_calculator_.setEgoPose(*odometry_msg);
  metrics_accumulator_.setEgoPose(*odometry_msg);
  obstacle_metrics_calculator_.setEgoPose(*odometry_msg);
  {
    getRouteData();
    if (route_handler_.isHandlerReady() && odometry_msg) {
      AddLaneletMetricMsg(odometry_msg);
    }

    const auto acc_msg = accel_sub_->take_data();
    if (acc_msg && odometry_msg) {
      AddKinematicStateMetricMsg(*acc_msg, odometry_msg);
    }
  }
}

void PlanningEvaluatorNode::onReferenceTrajectory(const std::shared_ptr<const Trajectory> traj_msg)
{
  if (!traj_msg) {
    return;
  }
  metrics_calculator_.setReferenceTrajectory(*traj_msg);
}

void PlanningEvaluatorNode::onObjects(const std::shared_ptr<const PredictedObjects> objects_msg)
{
  if (!objects_msg) {
    return;
  }
  obstacle_metrics_calculator_.setPredictedObjects(*objects_msg);
}

void PlanningEvaluatorNode::onSteering(const std::shared_ptr<const SteeringReport> steering_msg)
{
  if (!steering_msg) {
    return;
  }
  metrics_accumulator_.setSteerData(*steering_msg);
  if (metrics_for_publish_.count(Metric::steer_change_count) != 0) {
    metrics_accumulator_.addMetricMsg(Metric::steer_change_count, metrics_msg_);
  }
}

void PlanningEvaluatorNode::onBlinker(const std::shared_ptr<const TurnIndicatorsReport> blinker_msg)
{
  if (!blinker_msg) {
    return;
  }
  metrics_accumulator_.setBlinkerData(*blinker_msg);
  if (metrics_for_publish_.count(Metric::blinker_change_count) != 0) {
    metrics_accumulator_.addMetricMsg(Metric::blinker_change_count, metrics_msg_);
  }
}

void PlanningEvaluatorNode::onPlanningFactors(
  const std::shared_ptr<const PlanningFactorArray> planning_factors,
  const std::string & module_name)
{
  if (!planning_factors || planning_factors->factors.empty()) {
    return;
  }
  metrics_accumulator_.setPlanningFactors(module_name, *planning_factors);

  if (metrics_for_publish_.count(Metric::stop_decision) != 0) {
    metrics_accumulator_.addMetricMsg(Metric::stop_decision, metrics_msg_, module_name);
  }
  if (metrics_for_publish_.count(Metric::abnormal_stop_decision) != 0) {
    metrics_accumulator_.addMetricMsg(Metric::abnormal_stop_decision, metrics_msg_, module_name);
  }
}

void PlanningEvaluatorNode::onValidationReports(
  const ValidationReportArray::ConstSharedPtr reports_msg)
{
  if (!reports_msg) {
    return;
  }
  metrics_accumulator_.trajectory_validation_accumulator.update(*reports_msg);
  if (metrics_for_publish_.count(Metric::trajectory_validation) != 0) {
    metrics_accumulator_.trajectory_validation_accumulator.addInstantMetricMsgs(
      *reports_msg, metrics_msg_);
    metrics_accumulator_.addMetricMsg(Metric::trajectory_validation, metrics_msg_);
  }
}

bool PlanningEvaluatorNode::isFinite(const TrajectoryPoint & point)
{
  const auto & o = point.pose.orientation;
  const auto & p = point.pose.position;
  const auto & v = point.longitudinal_velocity_mps;
  const auto & w = point.lateral_velocity_mps;
  const auto & a = point.acceleration_mps2;
  const auto & z = point.heading_rate_rps;
  const auto & f = point.front_wheel_angle_rad;
  const auto & r = point.rear_wheel_angle_rad;

  return std::isfinite(o.x) && std::isfinite(o.y) && std::isfinite(o.z) && std::isfinite(o.w) &&
         std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && std::isfinite(v) &&
         std::isfinite(w) && std::isfinite(a) && std::isfinite(z) && std::isfinite(f) &&
         std::isfinite(r);
}
}  // namespace planning_diagnostics

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(planning_diagnostics::PlanningEvaluatorNode)

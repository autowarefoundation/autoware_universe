# Planning Evaluator

## Purpose

This package provides nodes that generate various metrics to evaluate the quality of planning.

Metrics can be published in real time and saved to a JSON file when the node is shut down:

- `metrics_for_publish`:
  - Metrics listed in `metrics_for_publish` are calculated and published to the topic.

- `metrics_for_output`:
  - Metrics listed in `metrics_for_output` are saved to a JSON file when the node shuts down (if `output_metrics` is set to `true`).
  - These metrics include statistics derived from `metrics_for_publish` and additional information such as parameters and descriptions.

## Metrics

All possible metrics are defined in the `Metric` enumeration located in:

- `include/autoware/planning_evaluator/metrics/metric.hpp`
- `include/autoware/planning_evaluator/metrics/output_metric.hpp`

These files also provide string conversions and human-readable descriptions for use in output files.

### Metric Classifications

#### By Data Type

1. **Statistics-based Metrics**:
   - Calculated using `autoware_utils::Accumulator`, which tracks minimum, maximum, mean, and count values.
   - Sub-metrics: `/mean`, `/min`, `/max`, and `/count`.

2. **Value-based Metrics**:
   - Metrics with a single value.
   - Sub-metrics: `/value`.
   - Some metrics with older implementations use the statistics-based format of `/mean`, `/min`, `/max`, but all values are the same.

3. **Count-based Metrics**:
   - Count occurrences of specific events over a time period.
   - Sub-metrics: `/count`, or `/count_in_duration`.

#### By Purpose

1. [Trajectory Metrics](#trajectory-metrics)
2. [Trajectory Deviation Metrics](#trajectory-deviation-metrics)
3. [Trajectory Stability Metrics](#trajectory-stability-metrics)
4. [Trajectory Obstacle Metrics](#trajectory-obstacle-metrics)
5. [Modified Goal Metrics](#modified-goal-metrics)
6. [Planning Factor Metrics](#planning-factor-metrics)
7. [Steering Metrics](#steering-metrics)
8. [Blinker Metrics](#blinker-metrics)
9. [Trajectory validation metrics](#trajectory-validation-metrics)
10. [Other Information](#other-information)

## Detailed Metrics

### Trajectory Metrics

Evaluates the current trajectory `T(0)` itself.
Metrics are calculated and published when a trajectory is received.

#### Implemented metrics

- **`curvature`**: Statistics of curvature at each trajectory point.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`point_interval`**: Statistics of distances between consecutive trajectory points.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`relative_angle`**: Statistics of angles between consecutive trajectory points.
  - Parameters: `trajectory.min_point_dist_m` (minimum distance between points).
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`resampled_relative_angle`**: Similar to `relative_angle`, but considers a point at a fixed distance (e.g., half the vehicle length) for angle calculation from the current point as the next point to calculate the relative angle, instead of using the immediately adjacent point.

- **`length`**: Total trajectory length.
  - Sub-metrics: Value-based metric, but using the statistics-based format of `/mean`, `/min`, `/max` with the same value.
  - Sub-metrics to output: `/mean`, `/min`, `/max` for the published data.

- **`duration`**: Expected driving time to travel the trajectory.
  - Sub-metrics: Value-based metric, but using the statistics-based format of `/mean`, `/min`, `/max` with the same value.
  - Sub-metrics to output: `/mean`, `/min`, `/max` for the published data.

- **`velocity`**: Statistics of velocity at each trajectory point.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`acceleration`**: Statistics of acceleration at each trajectory point.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`jerk`**: Statistics of jerk at each trajectory point.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

### Trajectory Deviation Metrics

Evaluates the trajectory deviation by comparing the trajectory `T(0)` and the reference trajectory.

Metrics are calculated and publish only when the node receives a trajectory.

The following information are used to calculate metrics:

- the trajectory `T(0)`.
- the _reference_ trajectory assumed to be used as the reference to plan `T(0)`.

#### Implemented metrics

- **`lateral_deviation`**: Statistics of the lateral deviation between trajectory points and the closest reference trajectory points.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`yaw_deviation`**: Statistics of the yaw deviation between trajectory points and the closest reference trajectory points.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`velocity_deviation`**: Statistics of the velocity deviation between trajectory points and the closest reference trajectory points.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

### Trajectory Stability Metrics

Evaluates the trajectory stability by comparing the trajectory `T(0)` and previous trajectory `T(-1)`.

Metrics are calculated and publish only when the node receives a trajectory.

The following information are used to calculate metrics:

- the trajectory `T(0)` itself.
- the previous trajectory `T(-1)`.
- the current ego odometry.

#### Implemented metrics

**`stability`**: Statistics of the lateral deviation between `T(0)` and `T(-1)` within a lookahead duration and distance.

- Parameters: `trajectory.lookahead.max_time_s`, `trajectory.lookahead.max_dist_m`.
- Sub-metrics to publish: `/mean`, `/min`, `/max`.
- Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`stability_frechet`**: Frechet distance between `T(0)` and `T(-1)` within a lookahead duration and distance.
  - Parameters: Same as `stability`.
  - Sub-metrics to publish: `/mean`, `/min`, `/max`.
  - Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

- **`lateral_trajectory_displacement_local`**: Absolute lateral displacement between `T(0)` and `T(-1)` at the ego position.
  - Sub-metrics to publish: Value-based metric, but using the statistics-based format.
  - Sub-metrics to output: `/mean`, `/min`, `/max` for the published data.

- **`lateral_trajectory_displacement_lookahead`**: Statistics of absolute lateral displacement between `T(0)` and `T(-1)` within a lookahead duration.
- Parameters: `trajectory.evaluation_time_s`.
- Sub-metrics to publish: `/mean`, `/min`, `/max`.
- Sub-metrics to output: The same as above but take the published data as data point instead of each trajectory point.

### Trajectory Obstacle Metrics

Evaluate the safety of `T(0)` with respect to obstacles.

Metrics are calculated and published only when the node receives a trajectory and perception results.

The following information are used to calculate metrics:

- the trajectory `T(0)`.
- the set of objects in the environment.

The default output is `/worst` across objects. Set `obstacle.worst_only` to `false` to also publish
`/{object_uuid}`. Only applicable values enter the aggregate. The output file summarizes `/worst`
with `/mean`, `/min` and `/max`.

TTC, PET and DRAC use the same sampled encounter. The ego timeline starts at the measured speed and
uses the planned speed profile by default, with the configured deceleration limit. For each
sampled segment of length `ds`, elapsed time is `2 ds / |v_start + v_end|`. The sum of these
segment lengths gives distance along the path, including through a turn. Set
`obstacle.use_ego_traj_vel` to `false` for constant ego speed. Predictions use the highest-confidence
path at its own time step. The first prediction segment starts at the first predicted pose,
even when it differs from the measurement used for current overlap and distance. With no
usable timed path the object moves at its initial velocity.
Evaluation ends at the first ego stop, trajectory end or end of the timed prediction, whichever
comes first. When a prediction ends between two ego samples, the final check uses the ego
position at that exact time, assuming constant acceleration within the segment. Neither
participant reacts to the other in this prediction.

- `obstacle.stop_velocity_mps` suppresses future encounter metrics at or below this ego speed
  (default 0.2777 m/s). The test runs independently on every frame, without hysteresis.
  Speeds alternating between 0.25 and 0.30 m/s therefore alternate between suppressing and
  evaluating future encounters. PET also uses this threshold for object motion.
- `obstacle.collision_thr_m` expands the ego footprint in the road plane.
- `obstacle.min_time_interval_s` and `obstacle.min_spatial_interval_m` thin the ego trajectory.
- `obstacle.max_relative_displacement_m` sets the target travel between contact checks
  (default 0.1 m). The evaluator splits the timeline at both vehicles' samples. It skips a
  segment if the projections of both vehicles' swept footprints stay separate on an ego axis,
  allowing for changes in roll, pitch and yaw. It checks potential encounters at a target
  spacing of 10 ms or less.
  Higher relative speeds, acceleration or footprint rotation can shorten that step further.
  Each interval has at most 256 subdivisions.
  Brief contacts can still fall between checks.

For a local timing check, run the release build of `test_planning_evaluator` with
`--gtest_also_run_disabled_tests --gtest_filter=ObstacleMetrics.DISABLED_OneHundredObjectsWithinOneCycle`.
It exercises 100 objects with eight-second predictions and checks ten warmed-up calculator
cycles against 100 ms each. This opt-in benchmark excludes ROS transport and node overhead.

#### Implemented metrics

- **`obstacle_distance`** measures the minimum distance in meters from the current object center to
  a sampled ego path point, including geometry beyond a planned stop.
- **`obstacle_overlap_count/worst`** counts objects already overlapping the ego footprint in this
  frame, including while stopped. An empty object array gives zero. This count measures geometric
  overlap and cannot establish physical contact. These objects are excluded from future encounters.
- **`obstacle_ttc`** estimates the first contact time in seconds. When a check finds overlap,
  bisection refines the transition from the preceding separated poses. The evaluator excludes
  rear impacts when the object was entirely behind ego and its forward motion exceeded its
  lateral motion. On a bend, either vehicle's forward axis can establish separation for
  similarly oriented vehicles. Side entry by either participant keeps the conflict, including
  when ego changes lanes in front of a faster vehicle.
  - A rear vehicle can enter the lateral corridor before it reaches the start of the ego path.
    In that case the evaluator traces continuous sideways motion back from contact, using the
    local ego heading where the paths overlap. A slow drift away from the centerline after
    crossing behind ego ends the entry.
  - Once the vehicle settles into following, a later rear impact is excluded. The lateral
    speed and width criteria are the same as for PET below.
- **`obstacle_pet`** estimates the minimum positive gap in seconds between the vehicles occupying
  the **same location** on their predicted paths. A crossing can have a positive gap even when both
  vehicles are inside different parts of the intersection at the same time. A predicted collision
  excludes that object even when TTC publication is disabled. Both TTC and PET take the minimum
  applicable value for `/worst`.
  - When ego arrives second, include lead vehicles. At a steady 10 m/s with a 6 m bumper gap, PET
    is 0.6 s. When ego arrives first, require lateral entry by either vehicle or a lateral exit
    by the object. This excludes ordinary rear followers while keeping shallow cut-ins without
    an angle threshold.
  - A rear merge ends when the object follows ego through a shared location with lateral
    speed at or below `stop_velocity_mps` in the local ego frame and the lateral projections
    overlap by at least 90% of the narrower projected width. For two parallel 2 m wide cars
    this allows a centerline offset of 0.2 m. A later drift does not restart the merge. If
    the object leaves to the side, evaluate the departure after the last following pose.
    When there was no side entry, a rear vehicle moving forward parallel to the path can
    follow at a larger lateral offset. Exclude prior travel while its center stays within
    the lateral bounds of the ego footprint and its lateral speed stays at or below the
    same threshold. This heuristic can affect the measured gap on bends and partial lane changes.
  - Ignore object segments at or below `stop_velocity_mps`. For an initially stopped object,
    require the predicted center to move farther from its initial position than the threshold
    speed times two seconds (or the shared horizon if shorter). This rejects short tracking jumps
    while allowing a stopped vehicle to start moving. It can also suppress genuine small motions.
  - Keep the object's original prediction points between ego samples so a change in speed
    or direction can determine the minimum gap. Consider neighboring pairs of path segments
    with independent ego and object times. On each separating axis, interpolate the projected
    footprint limits and retain time pairs with overlapping projections. Minimize the absolute time
    difference over this set. Separate visits to the same location, including both legs of a
    U-turn, can contribute different gaps. Simultaneous contact has no positive gap.
  - This interpolation is exact for constant-velocity translation of convex footprints within
    a segment. Rotation and acceleration between samples are approximations. A crossing with no
    sampled spatial overlap can be missed. Both times must lie within the shared horizon.

- **`obstacle_drac`** estimates the positive braking magnitude in m/s² that ego would need
  starting now for a predicted collision target. The largest per-object value is `/worst`,
  including positive infinity.

#### Braking model

The plan determines which objects have a predicted collision. For each such object the braking
calculation starts from measured speed `v` and follows the same geometric path with constant
longitudinal deceleration `b` until rest. At time `t`, distance along that path is
`vt - bt²/2` while moving and `v²/(2b)` after stopping. The object's speed and direction may
vary throughout its prediction. A plan that accelerates into a
collision can therefore have a TTC even when maintaining the current speed requires no braking.

All targets use the same finite horizon. For a collision target, the braking check includes
the ego sample times, original prediction knots, first detected overlapping pose and final time.
It subdivides each resulting interval with a target spacing of 20 ms, capped at 64 subdivisions
per interval. The braking search also keeps the first overlapping position and the final
position on the ego path. For sparse waypoints it adds intermediate footprints at a target
spacing of one vehicle width, with at most 256 subdivisions per segment. These additional
footprints only affect braking calculations.

At each time `t`, the evaluator finds contiguous stretches of the ego path where the two
footprints would intersect. A bus spanning both legs of a U-turn can occupy two separate
stretches while the bend between them remains clear. Footprint transitions are refined by
interpolation. An occupied path endpoint provides no evidence that ego can pass the object.
The braking magnitude to reach distance `s` is `2 (vt - s) / t²` while moving and `v² / (2s)`
if already stopped. Applying this inverse to each stretch gives an interval of braking
magnitudes that cause contact. The upper end of the union component containing zero is the
critical threshold. Stronger braking can cause another conflict later.

For a constant-speed leader on a straight path, the result approaches the
[classical following DRAC](https://github.com/eclipse-sumo/sumo/blob/main/docs/web/docs/Simulation/Output/SSM_Device.md#drac)
`(v - v_lead)² / (2 gap)` when ego is faster and the prediction covers the critical time
`2 gap / (v - v_lead)`. The gap is the current path distance to footprint contact.
For a 10 m gap and a 2 m/s closing speed, a 6 s horizon gives 0.111 m/s² and a horizon
of at least 10 s gives 0.200 m/s². Predictions are never extended to reach this limit.

These thresholds assume no reaction delay or vehicle braking limit. For a predicted collision
the node retains TTC and distinguishes three outcomes.

| Braking outcome within the prediction horizon                  | DRAC                                                            |
| -------------------------------------------------------------- | --------------------------------------------------------------- |
| Maintaining the current speed avoids contact                   | Omitted                                                         |
| A finite constant deceleration avoids contact                  | Required magnitude, even above the vehicle's braking capability |
| No finite constant deceleration avoids contact along this path | Positive infinity (`inf`)                                       |

The ROS metric value for positive infinity is the string `inf`. The JSON summary stores finite
statistics as numbers. If any frame has infinite DRAC, the maximum and mean are the string
`"inf"`. The minimum stays numeric if any finite frame exists, otherwise it is also `"inf"`.
The count includes both finite and infinite results.

A missing DRAC does not establish safety. Aggregating individual requirements
does not establish that a single braking maneuver avoids all objects. The model uses planar
footprints. Sparse samples can miss a brief contact or a gap between occupied stretches.
Use caution on grade-separated roads and with truncated predictions.

### Modified Goal Metrics

Evaluate deviations between the modified goal and the ego position.

Metrics are calculated and publish only when the node receives a modified goal message.

#### Implemented metrics

- **`modified_goal_longitudinal_deviation`**: Statistics of the longitudinal deviation between the modified goal and the current ego position.
  - Sub-metrics to publish: Value-based metric, but using the statics-based format.
  - Sub-metrics to output: `/mean`, `/min`, `/max` for the published data.

- **`modified_goal_lateral_deviation`**: Statistics of the lateral deviation between the modified goal and the current ego position.
  - Sub-metrics to publish: Value-based metric, but using the statics-based format.
  - Sub-metrics to output: `/mean`, `/min`, `/max` for the published data.

- **`modified_goal_yaw_deviation`**: Statistics of the yaw deviation between the modified goal and the current ego position.
  - Sub-metrics to publish: Value-based metric, but using the statics-based format.
  - Sub-metrics to output: `/mean`, `/min`, `/max` for the published data.

### Planning Factor Metrics

Evaluates the behavior of each planning module by checking planning factors.

Metrics are calculated and publish only when the node receives that planning factors published by each module.

The modules listed in the `module_list` in the parameter file are evaluated.

#### Implemented metrics

- **`stop_decision`**: Evaluate stop decisions for each module.
  - Parameters:
    - `stop_decision.time_count_threshold_s`: time threshold to count a stop decision as a new one.
    - `stop_decision.dist_count_threshold_m`: distance threshold to count a stop decision as a new one.
    - `stop_decision.topic_prefix`: topic prefix for planning factors
    - `stop_decision.module_list`: list of modules' names to check, the `{topic_prefix}/{module_name}` should be a valid topic.
  - Sub-metrics to publish:
    - `/{module_name}/keep_duration`(value-based): the time current stop decision keeps.
    - `/{module_name}/distance_to_stop`(value-based): the distance to the stop line.
    - `/{module_name}/count`(count-based): the stop decision index, in other words, the number of stop decisions made by the module.
  - Sub-metrics to output:
    - `/{module_name}/keep_duration/mean`, `/{module_name}/keep_duration/min`, `/{module_name}/keep_duration/max`: the statistics of the published keep_duration.
    - `/{module_name}/count`: the total number of stop decisions.

- **`abnormal_stop_decision`**: Evaluate abnormal stop decisions for each module.
  - A stop decision is considered as abnormal if the ego cannot stop with the current velocity and the maximum deceleration limit.
  - Parameters:
    - `stop_decision.abnormal_deceleration_threshold_mps2`: maximum deceleration limit to consider the stop decision as abnormal.
    - Other parameters are shared with `stop_decision`.
  - Sub-metrics to publish: The same as `stop_decision`.
  - Sub-metrics to output: The same as `stop_decision`.

### Blinker Metrics

Evaluates the blinker status of the vehicle.

Metrics are calculated and publish only when the node receives a turn indicators report message.

#### Implemented metrics

- **`blinker_change_count`**: Count blinker status changes.
  - A change is counted when the blinker status transitions from off/left to right, or from off/right to left.
- Parameters:
  - `blinker_change_count.window_duration_s`: duration to count the changes for publishing.
- Sub-metrics to publish: `/count_in_duration`.
- Sub-metrics to output:
  - `/count_in_duration/min`, `/count_in_duration/max`, `/count_in_duration/mean`: the statistics of the published keep_duration.
  - `/count`: total number of changes.

### Steering Metrics

Evaluates the steering status of the vehicle.

Metrics are calculated and publish only when the node receives a steering report message.

### Implemented metrics

- **`steer_change_count`**: Count steering rate changes.
  - A change is counted when the steering rate changes from positive/0 to negative or from negative/0 to positive.
  - Parameters:
    - `steer_change_count.window_duration_s`: duration to count the changes for publishing.
    - `steer_change_count.steer_rate_margin`: margin to consider the steer rate as 0.
  - Sub-metrics to publish: `/count_in_duration`.
  - Sub-metrics to output:
    - `/count_in_duration/min`, `/count_in_duration/max`, `/count_in_duration/mean`: the statistics of the published keep_duration.
    - `/count`: total number of changes.

### Trajectory validation metrics

Accumulates validation results from `autoware_trajectory_validator` (`ValidationReportArray`).

Metrics are calculated and published only when the node receives a message on `~/input/validation_reports`.

#### Implemented metrics

- **`trajectory_validation`**: Error span statistics for each candidate trajectory and for each metric row reported by validators.
  - **Scopes** (prefixed by `trajectory_validation/` in published names):
    - `/{generator_name}`: whole-trajectory result from `ValidationReport.level`.
    - `/{generator_name}/{validator_name}/{metric_name}`: per-row result from each `MetricReport` (names matching `check_*_<object-uuid>` patterns may be excluded; see implementation).
  - Parameters:
    - `trajectory_validation.count_other_than_safe_as_error`: if `true`, any level other than SAFE (including LOW_CAUTION) counts as error; if `false`, HIGH_CAUTION and above count as error.
  - Sub-metrics to publish (value-based):
    - `/{scope}/value`: instantaneous `MetricReport.metric_value` for metric-row scopes (`trajectory_feasibility` excluded; use `error_duration` instead).
    - `/{scope}/error_duration`: current accumulated duration of the active error span for that scope (seconds).
    - `/{scope}/error_count`: number of error episodes (transitions into error) for that scope.
  - Sub-metrics to output:
    - `/{scope}/error_duration/min`, `/{scope}/error_duration/max`, `/{scope}/error_duration/mean`: statistics over completed error-span durations.
    - `/{scope}/error_duration/total`: sum of all completed error-span durations (seconds).
    - `/{scope}/error_count`: total error episodes.
    - `/{scope}/value/min`, `/{scope}/value/max`, `/{scope}/value/count`: session statistics over published `metric_value` samples.
    - `/{scope}/value/mean`: also output for non-`check_*` metrics (e.g. speed, DRAC, RSS).

### Other Information

Additional useful information related to planning:

#### Implemented metrics

- **`kinematic_state`**: Current kinematic state of the vehicle
  - Sub-metrics to publish:
    - `/velocity`: current ego velocity.
    - `/acceleration`: current ego acceleration.
    - `/jerk`: current ego jerk.

- **`ego_lane_info`**: Lanelet information.
  - Sub-metrics to publish:
    - `/lanelet_id`: ID of the lanelet where the ego is located.
    - `/s`: Arc length of ego position in the lanelet.
    - `/t`: Lateral offset of ego position in the lanelet.

## Inputs / Outputs

### Inputs

| Name                             | Type                                                        | Description                                       |
| -------------------------------- | ----------------------------------------------------------- | ------------------------------------------------- |
| `~/input/trajectory`             | `autoware_planning_msgs::msg::Trajectory`                   | Main trajectory to evaluate                       |
| `~/input/reference_trajectory`   | `autoware_planning_msgs::msg::Trajectory`                   | Reference trajectory to use for deviation metrics |
| `~/input/objects`                | `autoware_perception_msgs::msg::PredictedObjects`           | Obstacles                                         |
| `~/input/modified_goal`          | `autoware_planning_msgs::msg::PoseWithUuidStamped`          | Modified goal                                     |
| `~/input/odometry`               | `nav_msgs::msg::Odometry`                                   | Current odometry of the vehicle                   |
| `~/input/route`                  | `autoware_planning_msgs::msg::LaneletRoute`                 | Route information                                 |
| `~/input/vector_map`             | `autoware_map_msgs::msg::LaneletMapBin`                     | Vector map information                            |
| `~/input/acceleration`           | `geometry_msgs::msg::AccelWithCovarianceStamped`            | Current acceleration of the vehicle               |
| `~/input/steering_status`        | `autoware_vehicle_msgs::msg::SteeringReport`                | Current steering of the vehicle                   |
| `~/input/turn_indicators_status` | `autoware_vehicle_msgs::msg::TurnIndicatorsReport`          | Current blinker status of the vehicle             |
| `~/input/validation_reports`     | `autoware_trajectory_validator::msg::ValidationReportArray` | Trajectory validation reports                     |
| `{topic_prefix}/{module_name}`   | `autoware_internal_planning_msgs::msg::PlanningFactorArray` | Planning factors of each module to evaluate       |

### Outputs

Each publishing-based metric is published on the same topic.

| Name                         | Type                                                | Description                            |
| ---------------------------- | --------------------------------------------------- | -------------------------------------- |
| `~/metrics`                  | `tier4_metric_msgs::msg::MetricArray`               | MetricArray with all published metrics |
| `~/debug/processing_time_ms` | `autoware_internal_debug_msgs::msg::Float64Stamped` | Node processing time in milliseconds   |

- If `output_metrics = true`, the evaluation node writes the output-based metrics measured during its lifetime
  to `<ros2_logging_directory>/autoware_metrics/<node_name>-<time_stamp>.json` when shut down.

## Parameters

{{ json_to_markdown("evaluator/autoware_planning_evaluator/schema/autoware_planning_evaluator.schema.json") }}

## Assumptions / Known limits

There is a strong assumption that when receiving a trajectory `T(0)`,
it has been generated using the last received reference trajectory and objects.
This can be wrong if a new reference trajectory or objects are published while `T(0)` is being calculated.

Precision is currently limited by the resolution of the trajectories.
It is possible to interpolate the trajectory and reference trajectory to increase precision but would make computation significantly more expensive.

## Future extensions / Unimplemented parts

- Use `Route` or `Path` messages as reference trajectory.
- The collision assessment metrics (done in another node <https://tier4.atlassian.net/browse/AJD-263>).
- `motion_evaluator_node`.
  - Node which constructs a trajectory over time from the real motion of ego.
  - Only a proof of concept is currently implemented.
- Take into account the shape, not only the centroid of the object for the obstacle metrics.

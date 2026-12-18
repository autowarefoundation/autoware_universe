# autoware_operation_mode_transition_manager

## Purpose / Use cases

This package provides the `autonomous_mode_transition_flag_node`, which decides whether the transition to the autonomous mode is available and whether it is completed.

Note that the package name is a remnant of the former functionality. This package used to provide a node that managed the operation mode transitions, but that functionality has been moved to the `autoware_driving_mode_manager` package, and only the transition condition check remains here. The `autoware_driving_mode_manager` uses the flags published by this node as the driving mode flags of the `autonomous` driving mode.

These flags are additional flags intended for switching to the autonomous mode while the vehicle is being driven manually.
They check that the vehicle state is consistent with the trajectory and the control command so that the switch does not cause sudden motion.
The basic availability of the autonomous mode (e.g. whether the planning and control components are working) is expected to be determined by diagnostics.

### Features

- Check whether the transition to the autonomous mode is available (safe or not).
- Check whether the transition to the autonomous mode is completed (the vehicle follows the trajectory stably).

## Design

The node periodically (`frequency_hz`) takes the latest inputs and evaluates the following two conditions.

- **Transition available**: the vehicle state and the control command are within `engage_acceptable_limits`, so it is safe to start the autonomous mode.
- **Transition completed**: the deviation between the vehicle and the trajectory has been within `stable_check` limits for `stable_check.duration`.

The results are sent to the `autoware_driving_mode_manager` as follows.

- The available flag is published as a diagnostic status. It is expected to be aggregated by the diagnostic graph and reported as the available flag of the driving mode.
- The completed flag is published directly as the stable flag of the driving mode. The driving mode ID is obtained from the driving mode info by the name `autonomous`.

The node also publishes a debug topic that shows the details of each check.
Note that the `status`, `in_autoware_control`, and `in_transition` fields of the debug topic are no longer set by this node. Use the `/system/operation_mode/state` topic or the `~/debug/request` topic of the `autoware_driving_mode_manager` instead.

## Inputs / Outputs

### Inputs

| Name                              | Type                                    | Description                                                                           |
| :-------------------------------- | :-------------------------------------- | :------------------------------------------------------------------------------------ |
| `kinematics`                      | `nav_msgs/msg/Odometry`                 | Ego vehicle state.                                                                    |
| `trajectory`                      | `autoware_planning_msgs/msg/Trajectory` | Planning trajectory.                                                                  |
| `control_cmd`                     | `autoware_control_msgs/msg/Control`     | Control command to the vehicle.                                                       |
| `trajectory_follower_control_cmd` | `autoware_control_msgs/msg/Control`     | Control command from the trajectory follower. Used to check the vehicle stop command. |
| `/system/driving_mode/info`       | `tier4_system_msgs/msg/DrivingModeInfo` | Driving mode list. Used to find the ID of the `autonomous` driving mode.              |

### Outputs

| Name                          | Type                                                                                 | Description                                                                   |
| :---------------------------- | :----------------------------------------------------------------------------------- | :---------------------------------------------------------------------------- |
| `/system/driving_mode/stable` | `tier4_system_msgs/msg/DrivingModeFlag`                                              | Stable flag of the `autonomous` driving mode (same as the completed flag).    |
| `/diagnostics`                | `diagnostic_msgs/msg/DiagnosticArray`                                                | Available flag as a diagnostic status (`<node name>: mode_change_available`). |
| `~/debug_info`                | `autoware_operation_mode_transition_manager/msg/OperationModeTransitionManagerDebug` | Detailed information about the transition checks.                             |

## Parameters

{{ json_to_markdown("control/autoware_operation_mode_transition_manager/schema/operation_mode_transition_manager.schema.json") }}

| Name                               | Type     | Description                                                                                                                                                                                                                                                                                                                                                                                                                   | Default value |
| :--------------------------------- | :------- | :---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | :------------ |
| `frequency_hz`                     | `double` | running hz                                                                                                                                                                                                                                                                                                                                                                                                                    | 10.0          |
| `enable_engage_on_driving`         | `bool`   | Set true if you want to engage the autonomous driving mode while the vehicle is driving. If set to false, it will deny Engage in any situation where the vehicle speed is not zero. Note that if you use this feature without adjusting the parameters, it may cause issues like sudden deceleration. Before using, please ensure the engage condition and the vehicle_cmd_gate transition filter are appropriately adjusted. | false         |
| `check_engage_condition`           | `bool`   | If false, autonomous transition is always available                                                                                                                                                                                                                                                                                                                                                                           | false         |
| `nearest_dist_deviation_threshold` | `double` | distance threshold used to find nearest trajectory point                                                                                                                                                                                                                                                                                                                                                                      | 3.0           |
| `nearest_yaw_deviation_threshold`  | `double` | angle threshold used to find nearest trajectory point                                                                                                                                                                                                                                                                                                                                                                         | 1.57          |

For `engage_acceptable_limits` related parameters:

| Name                          | Type     | Description                                                                                                                   | Default value |
| :---------------------------- | :------- | :---------------------------------------------------------------------------------------------------------------------------- | :------------ |
| `allow_autonomous_in_stopped` | `bool`   | If true, autonomous transition is available when the vehicle is stopped even if other checks fail.                            | true          |
| `dist_threshold`              | `double` | the distance between the trajectory and ego vehicle must be within this distance for `Autonomous` transition.                 | 1.5           |
| `yaw_threshold`               | `double` | the yaw angle between trajectory and ego vehicle must be within this threshold for `Autonomous` transition.                   | 0.524         |
| `speed_upper_threshold`       | `double` | the velocity deviation between control command and ego vehicle must be within this threshold for `Autonomous` transition.     | 10.0          |
| `speed_lower_threshold`       | `double` | the velocity deviation between the control command and ego vehicle must be within this threshold for `Autonomous` transition. | -10.0         |
| `acc_threshold`               | `double` | the control command acceleration must be less than this threshold for `Autonomous` transition.                                | 1.5           |
| `lateral_acc_threshold`       | `double` | the control command lateral acceleration must be less than this threshold for `Autonomous` transition.                        | 1.0           |
| `lateral_acc_diff_threshold`  | `double` | the lateral acceleration deviation between the control command must be less than this threshold for `Autonomous` transition.  | 0.5           |

For `stable_check` related parameters:

| Name                    | Type     | Description                                                                                                                       | Default value |
| :---------------------- | :------- | :-------------------------------------------------------------------------------------------------------------------------------- | :------------ |
| `duration`              | `double` | the stable condition must be satisfied for this duration to complete the transition.                                              | 0.1           |
| `dist_threshold`        | `double` | the distance between the trajectory and ego vehicle must be within this distance to complete `Autonomous` transition.             | 1.5           |
| `yaw_threshold`         | `double` | the yaw angle between trajectory and ego vehicle must be within this threshold to complete `Autonomous` transition.               | 0.262         |
| `speed_upper_threshold` | `double` | the velocity deviation between control command and ego vehicle must be within this threshold to complete `Autonomous` transition. | 2.0           |
| `speed_lower_threshold` | `double` | the velocity deviation between control command and ego vehicle must be within this threshold to complete `Autonomous` transition. | -2.0          |

## Engage check behavior on each parameter setting

This matrix describes the scenarios in which the vehicle can be engaged based on the combinations of parameter settings:

| `enable_engage_on_driving` | `check_engage_condition` | `allow_autonomous_in_stopped` | Scenarios where engage is permitted                               |
| :------------------------: | :----------------------: | :---------------------------: | :---------------------------------------------------------------- |
|             x              |            x             |               x               | Only when the vehicle is stationary.                              |
|             x              |            x             |               o               | Only when the vehicle is stationary.                              |
|             x              |            o             |               x               | When the vehicle is stationary and all engage conditions are met. |
|             x              |            o             |               o               | Only when the vehicle is stationary.                              |
|             o              |            x             |               x               | At any time (Caution: Not recommended).                           |
|             o              |            x             |               o               | At any time (Caution: Not recommended).                           |
|             o              |            o             |               x               | When all engage conditions are met, regardless of vehicle status. |
|             o              |            o             |               o               | When all engage conditions are met or the vehicle is stationary.  |

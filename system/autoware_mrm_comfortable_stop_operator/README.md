# mrm_comfortable_stop_operator

## Purpose

MRM comfortable stop operator is a node that generates comfortable stop commands according to the comfortable stop MRM order.

## Inner-workings / Algorithms

## Inputs / Outputs

### Input

| Name                             | Type                                                  | Description                                                                                |
| -------------------------------- | ----------------------------------------------------- | ------------------------------------------------------------------------------------------ |
| `~/input/current_velocity_limit` | `autoware_internal_planning_msgs::msg::VelocityLimit` | Currently applied velocity limit                                                           |
| `~/input/driving_mode_request`   | `tier4_system_msgs::msg::DrivingModeRequest`          | Requested driving mode. The MRM operates while the requested mode matches its own mode ID. |
| `~/input/driving_mode_info`      | `tier4_system_msgs::msg::DrivingModeInfo`             | Driving mode list. Used to look up the mode ID of `comfortable_stop`.                      |

### Output

| Name                            | Type                                                              | Description                         |
| ------------------------------- | ----------------------------------------------------------------- | ----------------------------------- |
| `~/output/velocity_limit`       | `autoware_internal_planning_msgs::msg::VelocityLimit`             | Velocity limit command              |
| `~/output/velocity_limit/clear` | `autoware_internal_planning_msgs::msg::VelocityLimitClearCommand` | Velocity limit clear command        |
| `~/output/driving_mode_active`  | `tier4_system_msgs::msg::DrivingModeFlag`                         | Whether the MRM is operating        |
| `~/output/mrm_state`            | `tier4_system_msgs::msg::DrivingModeMrmState`                     | MRM state (`NORMAL` or `OPERATING`) |

## Parameters

{{ json_to_markdown("system/autoware_mrm_comfortable_stop_operator/schema/mrm_comfortable_stop_operator.schema.json") }}

## Assumptions / Known limits

TBD.

# mrm_emergency_stop_operator

## Purpose

MRM emergency stop operator is a node that generates emergency stop commands according to the emergency stop MRM order.

## Inner-workings / Algorithms

## Inputs / Outputs

### Input

| Name                           | Type                                         | Description                                                                                                                   |
| ------------------------------ | -------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| `~/input/control/control_cmd`  | `autoware_control_msgs::msg::Control`        | Control command output from the last node of the control component. Used for the initial value of the emergency stop command. |
| `~/input/driving_mode_request` | `tier4_system_msgs::msg::DrivingModeRequest` | Requested driving mode. The MRM operates while the requested mode matches its own mode ID.                                    |
| `~/input/driving_mode_info`    | `tier4_system_msgs::msg::DrivingModeInfo`    | Driving mode list. Used to look up the mode ID of `emergency_stop`.                                                           |

### Output

| Name                                      | Type                                          | Description                         |
| ----------------------------------------- | --------------------------------------------- | ----------------------------------- |
| `~/output/mrm/emergency_stop/control_cmd` | `autoware_control_msgs::msg::Control`         | Emergency stop command              |
| `~/output/driving_mode_active`            | `tier4_system_msgs::msg::DrivingModeFlag`     | Whether the MRM is operating        |
| `~/output/mrm_state`                      | `tier4_system_msgs::msg::DrivingModeMrmState` | MRM state (`NORMAL` or `OPERATING`) |

## Parameters

{{ json_to_markdown("system/autoware_mrm_emergency_stop_operator/schema/mrm_emergency_stop_operator.schema.json") }}

## Assumptions / Known limits

TBD.

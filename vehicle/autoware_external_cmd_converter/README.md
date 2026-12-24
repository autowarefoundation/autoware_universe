# external_cmd_converter

`external_cmd_converter` is a node that converts desired mechanical input to acceleration and velocity by using accel/brake map.

## Algorithm

### How to calculate reference acceleration and velocity

A reference acceleration and velocity are derived from the throttle and brake values of external control commands.

#### Reference Acceleration

A reference acceleration is calculated from accel_brake_map based on values of a desired_pedal and a current velocity;

$$
    pedal_d = throttle_d - brake_d,
$$

$$
    acc_{ref} = Acc(pedal_d, v_{x,current}).
$$

| Parameter       | Description                                                        |
| --------------- | ------------------------------------------------------------------ |
| $throttle_d$    | throttle value of pedals command (`in/pedals_cmd.throttle`)        |
| $brake_d$       | brake value of pedals command (`in/pedals_cmd.brake`)              |
| $v_{x,current}$ | current longitudinal velocity (`in/odometry.twist.twist.linear.x`) |
| Acc             | accel_brake_map                                                    |

#### Reference Velocity

A reference velocity is calculated based on a current velocity and a reference acceleration:

$$
v_{ref} =
    v_{x,current} + k_{v_{ref}} \cdot \text{sign}_{gear} \cdot acc_{ref}.
$$

| Parameter            | Description                                                        |
| -------------------- | ------------------------------------------------------------------ |
| $acc_{ref}$          | reference acceleration                                             |
| $k_{v_{ref}}$        | reference velocity gain                                            |
| $\text{sign}_{gear}$ | gear command (`in/gear_cmd`) (Drive/Low: 1, Reverse: -1, Other: 0) |

## Input topics

| Name              | Type                                                 | Description                                                          |
| ----------------- | ---------------------------------------------------- | -------------------------------------------------------------------- |
| `in/pedals_cmd`   | autoware_adapi_v1_msgs::msg::PedalsCommand           | throttle and brake used to calculate the reference acceleration.     |
| `in/steering_cmd` | autoware_adapi_v1_msgs::msg::SteeringCommand         | steering tire angle and rotation rate passed to the control command. |
| `in/gear_cmd`     | autoware_vehicle_msgs::msg::GearCommand              | current command of gear.                                             |
| `in/heartbeat`    | autoware_adapi_v1_msgs::msg::ManualOperatorHeartbeat | heartbeat from the manual operator, used for the timeout check.      |
| `in/odometry`     | nav_msgs::msg::Odometry                              | twist topic in odometry is used.                                     |

## Output topics

| Name              | Type                                | Description                                                  |
| ----------------- | ----------------------------------- | ------------------------------------------------------------ |
| `out/control_cmd` | autoware_control_msgs::msg::Control | ackermann control command converted from the manual commands |

## Parameters

| Parameter                 | Type   | Description                                           |
| ------------------------- | ------ | ----------------------------------------------------- |
| `ref_vel_gain`            | double | reference velocity gain                               |
| `timer_rate`              | double | timer's update rate                                   |
| `wait_for_first_topic`    | bool   | if time out check is done after receiving first topic |
| `control_command_timeout` | double | time out check for control command                    |
| `emergency_stop_timeout`  | double | time out check for emergency stop command             |
| `csv_path_accel_map`      | string | path to the accel map csv                             |
| `csv_path_brake_map`      | string | path to the brake map csv                             |

## Limitation

tbd.

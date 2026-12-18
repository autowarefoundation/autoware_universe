# fault_injection

## Purpose

This package is used to convert pseudo system faults from PSim to Diagnostics and notify Autoware.
The component diagram is as follows:

![Component diagram of fault_injection package](img/component.drawio.svg)

## Fault injector CLI

`fault_injector.py` sends fault injection events from the command line with low latency.

`ros2 topic pub` creates a new node each time, and the node has to discover the fault injection node before it publishes. This takes a few seconds, and it adds discovery traffic to a running system.
`fault_injector.py` runs one resident server instead. The server keeps a node with a publisher that is already matched with the fault injection node, and takes events over a Unix socket. The client does not create a node, so an event is published within milliseconds of the command.

### Usage

Run it in a shell where the workspace is sourced and `ROS_DOMAIN_ID` is the domain of the fault injection node.

```bash
# Start the server before the test, so that the first event is not delayed.
# It returns when the server sees a subscriber of /simulation/events.
ros2 run autoware_fault_injection fault_injector.py start
# OK subscribers 1

# Inject a fault: EVENT LEVEL [EVENT LEVEL ...]
ros2 run autoware_fault_injection fault_injector.py send cpu_temperature_is_high 2
# OK cpu_temperature_is_high=2

# Recover from it (level 0), and inject another at the same time.
ros2 run autoware_fault_injection fault_injector.py send cpu_temperature_is_high 0 cpu_usage_is_high 1

# Check the server, and stop it after the test.
ros2 run autoware_fault_injection fault_injector.py ping
ros2 run autoware_fault_injection fault_injector.py stop
```

- `EVENT` is a key of `event_diag_list` of the fault injection node.
- `LEVEL` is the level of the injected diagnostic status: `0` (OK, that is, recover), `1` (WARN), `2` (ERROR) or `3` (STALE).
- `send` starts the server if it does not run. The first event then waits for the server to start (about 2 s), so run `start` beforehand.
- With `--config FILE` (a parameter file of the fault injection node, such as `config/fault_injection.param.yaml`), the server rejects names that are not in its `event_diag_list`. Without it, the server sends any name.
- `serve` runs the server in the foreground, for debugging.
- Every command prints `OK ...` or `NG <reason>`, and exits with 0 only on `OK`. For example, `send` prints `NG no subscriber of /simulation/events` when no fault injection node runs.

### Environment variables

| Name                    | Description                                                                           |
| ----------------------- | ------------------------------------------------------------------------------------- |
| `ROS_DOMAIN_ID`         | One server runs per user and domain.                                                  |
| `FAULT_INJECTOR_CONFIG` | Default of `--config`.                                                                |
| `FAULT_INJECTOR_TOPIC`  | Topic to publish to. Default: `/simulation/events`.                                   |
| `FAULT_INJECTOR_SOCK`   | Path of the Unix socket. Default: `/tmp/fault_injector_<user>_d<ROS_DOMAIN_ID>.sock`. |

The background server writes its log to `/tmp/fault_injector_<user>_d<ROS_DOMAIN_ID>.log`.

### Notes

- The server and the client must run on the same machine, as the same user, with the same `ROS_DOMAIN_ID`.
- `ros2 run` takes some time to find the package. For the lowest latency, run the installed script directly: `$(ros2 pkg prefix autoware_fault_injection)/lib/autoware_fault_injection/fault_injector.py send ...`.

## Test

```bash
source install/setup.bash
cd fault_injection
launch_test test/test_fault_injection_node.test.py
```

## Inner-workings / Algorithms

## Inputs / Outputs

### Input

| Name                        | Type                                           | Description            |
| --------------------------- | ---------------------------------------------- | ---------------------- |
| `~/input/simulation_events` | `tier4_simulation_msgs::msg::SimulationEvents` | simulation events      |
| `~/input/diagnostics`       | `diagnostic_msgs::msg::DiagnosticArray`        | Diagnostics from nodes |

### Output

| Name                   | Type                                    | Description                              |
| ---------------------- | --------------------------------------- | ---------------------------------------- |
| `~/output/diagnostics` | `diagnostic_msgs::msg::DiagnosticArray` | Diagnostics with fault injection applied |

### Notes

- Use separate input/output topics (default remaps are `/diagnostics` -> `~/input/diagnostics` and `/diagnostics/fault_injection` -> `~/output/diagnostics`) to avoid mixing raw and modified diagnostics.

## Parameters

None.

### Node Parameters

None.

### Core Parameters

None.

## Assumptions / Known limits

TBD.

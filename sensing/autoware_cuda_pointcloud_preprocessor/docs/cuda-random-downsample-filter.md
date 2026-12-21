# cuda_random_downsample_filter

## Purpose

This node is a CUDA accelerated version of the `RandomDownsampleFilter` available in [autoware_pointcloud_preprocessor](../../autoware_pointcloud_preprocessor/README.md). It limits the number of points in a cloud, for example to bound the cost of scan matching.

## Inner-workings / Algorithms

1. Each point gets a pseudo-random 64-bit key, computed from its index and the number of the frame. Within a frame, no two keys are equal.
2. The point indices are sorted by key, and the first `sample_num` of them are marked in a mask.
3. The marked points are copied whole, in their input order, by the same scan and gather step as `cuda_crop_box_filter`.

- The output has exactly `sample_num` points, or all points if the input has no more than that.
- All fields are copied unchanged, whatever the point layout.
- The keys do not depend on time or on a random device, so the same sequence of clouds always gives the same output.

## Inputs / Outputs

### Input

| Name                      | Type                                             | Description                               |
| ------------------------- | ------------------------------------------------ | ----------------------------------------- |
| `~/input/pointcloud`      | `sensor_msgs::msg::PointCloud2`                  | Input pointcloud's topic.                 |
| `~/input/pointcloud/cuda` | `negotiated_interfaces/msg/NegotiatedTopicsInfo` | Input pointcloud's type negotiation topic |

### Output

| Name                         | Type                                                | Description                                              |
| ---------------------------- | --------------------------------------------------- | -------------------------------------------------------- |
| `~/output/pointcloud`        | `sensor_msgs::msg::PointCloud2`                     | Downsampled pointcloud's topic                           |
| `~/output/pointcloud/cuda`   | `negotiated_interfaces/msg/NegotiatedTopicsInfo`    | Downsampled pointcloud's negotiation topic               |
| `/diagnostics`               | `diagnostic_msgs::msg::DiagnosticArray`             | Processing time, latency and pass rate                   |
| `~/debug/processing_time_ms` | `autoware_internal_debug_msgs::msg::Float64Stamped` | Processing time of the last cloud                        |
| `~/debug/latency_ms`         | `autoware_internal_debug_msgs::msg::Float64Stamped` | Time from the stamp of the last cloud to its publication |

## Parameters

### Core Parameters

{{ json_to_markdown("sensing/autoware_cuda_pointcloud_preprocessor/schema/cuda_random_downsample_filter.schema.json") }}

## Assumptions / Known limits

- The selection is uniform over the points, not over space: dense regions keep proportionally more points. Use `cuda_voxel_grid_downsample_filter` for an even spatial density.

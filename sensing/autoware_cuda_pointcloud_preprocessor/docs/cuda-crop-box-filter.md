# cuda_crop_box_filter

## Purpose

This node is a CUDA accelerated version of the `CropBoxFilter` available in [autoware_pointcloud_preprocessor](../../autoware_pointcloud_preprocessor/README.md).

`cuda_pointcloud_preprocessor` also crops, but only together with distortion correction and ring outlier filtering, and only for `PointXYZIRCAEDT` input. This node is for pipelines that need a crop box alone and want to stay on the GPU.

## Inner-workings / Algorithms

1. Each point is transformed into `base_frame` and tested against every crop box, which gives a mask. The kernel is the one `cuda_pointcloud_preprocessor` uses.
2. An inclusive scan over the mask gives the kept points their positions in the output.
3. The kept points are copied whole, in their input order, and their `x`, `y` and `z` are replaced by the transformed ones.

- A point is inside a box when it is strictly within all six bounds. A point on a face is outside, as in the CPU filter.
- With several boxes, a point is kept only if it passes all of them. A `negative` box passes the points outside it.
- Points with a NaN or infinite coordinate are always dropped, also by `negative` boxes.
- All other fields are copied unchanged, whatever the point layout.

## Inputs / Outputs

### Input

| Name                      | Type                                             | Description                               |
| ------------------------- | ------------------------------------------------ | ----------------------------------------- |
| `~/input/pointcloud`      | `sensor_msgs::msg::PointCloud2`                  | Input pointcloud's topic.                 |
| `~/input/pointcloud/cuda` | `negotiated_interfaces/msg/NegotiatedTopicsInfo` | Input pointcloud's type negotiation topic |

### Output

| Name                         | Type                                                | Description                                                  |
| ---------------------------- | --------------------------------------------------- | ------------------------------------------------------------ |
| `~/output/pointcloud`        | `sensor_msgs::msg::PointCloud2`                     | Cropped pointcloud's topic                                   |
| `~/output/pointcloud/cuda`   | `negotiated_interfaces/msg/NegotiatedTopicsInfo`    | Cropped pointcloud's negotiation topic                       |
| `/diagnostics`               | `diagnostic_msgs::msg::DiagnosticArray`             | Processing time, latency, pass rate and number of NaN points |
| `~/debug/processing_time_ms` | `autoware_internal_debug_msgs::msg::Float64Stamped` | Processing time of the last cloud                            |
| `~/debug/latency_ms`         | `autoware_internal_debug_msgs::msg::Float64Stamped` | Time from the stamp of the last cloud to its publication     |

## Parameters

### Core Parameters

{{ json_to_markdown("sensing/autoware_cuda_pointcloud_preprocessor/schema/cuda_crop_box_filter.schema.json") }}

## Assumptions / Known limits

- The input must have `x`, `y` and `z` as single `FLOAT32` fields. Other clouds are dropped with an error.
- The output is always in `base_frame`. The CPU filter's separate `input_frame` and `output_frame` are not supported.
- A cloud is dropped with a warning when the transform from its frame to `base_frame` is not available.

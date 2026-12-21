# laserscan based occupancy grid map

![laserscan_based_occupancy_grid_map_sample_image](./image/laserscan_based_occupancy_grid_map_sample_image.png)

## Inner-workings / Algorithms

The basic idea is to take a 2D laserscan and ray trace it to create a time-series processed occupancy grid map.

1. the node take a laserscan and make an occupancy grid map with one frame. ray trace is done by Bresenham's line algorithm.
   ![Bresenham's line algorithm](./image/bresenham.svg)
2. Optionally, obstacle point clouds and raw point clouds can be received and reflected in the occupancy grid map. The reason is that laserscan only uses the most foreground point in the polar coordinate system, so it throws away a lot of information. As a result, the occupancy grid map is almost an UNKNOWN cell.
   Therefore, the obstacle point cloud and the raw point cloud are used to reflect what is judged to be the ground and what is judged to be an obstacle in the occupancy grid map. The black and red dots represent raw point clouds, and the red dots represent obstacle point clouds. In other words, the black points are determined as the ground, and the red point cloud is the points determined as obstacles. The gray cells are represented as UNKNOWN cells.
   ![Bresenham's line algorithm](./image/update_with_pointcloud.svg)

3. Using the previous occupancy grid map, update the existence probability using a binary Bayesian filter (1). Also, the unobserved cells are time-decayed like the system noise of the Kalman filter (2).

$$
\hat{P_{o}} = \frac{(P_{o} *P_{z})}{(P_{o}* P_{z} + (1 - P_{o}) * \bar{P_{z}})} \tag{1}
$$

$$
\hat{P_{o}} = \frac{(P_{o} + 0.5 * \frac{1}{ratio})}{(\frac{1}{ratio} + 1)} \tag{2}
$$

## Inputs / Outputs

### Input

| Name                          | Type                       | Description                                                    |
| ----------------------------- | -------------------------- | -------------------------------------------------------------- |
| `~/input/laserscan`           | `sensor_msgs::LaserScan`   | laserscan                                                      |
| `~/input/obstacle_pointcloud` | `sensor_msgs::PointCloud2` | obstacle pointcloud                                            |
| `~/input/raw_pointcloud`      | `sensor_msgs::PointCloud2` | The overall point cloud used to input the obstacle point cloud |

### Output

| Name                          | Type                      | Description        |
| ----------------------------- | ------------------------- | ------------------ |
| `~/output/occupancy_grid_map` | `nav_msgs::OccupancyGrid` | occupancy grid map |

## Parameters

### Node Parameters

| Name                                | Type   | Description                                                                                                                                                    |
| ----------------------------------- | ------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `map_frame`                         | string | map frame                                                                                                                                                      |
| `base_link_frame`                   | string | base_link frame                                                                                                                                                |
| `input_obstacle_pointcloud`         | bool   | whether to use the optional obstacle point cloud? If this is true, `~/input/obstacle_pointcloud` topics will be received.                                      |
| `input_obstacle_and_raw_pointcloud` | bool   | whether to use the optional obstacle and raw point cloud? If this is true, `~/input/obstacle_pointcloud` and `~/input/raw_pointcloud` topics will be received. |
| `use_height_filter`                 | bool   | whether to height filter for `~/input/obstacle_pointcloud` and `~/input/raw_pointcloud`? By default, the height is set to -1~2m.                               |
| `map_length`                        | double | The length of the map. -100 if it is 50~50[m]                                                                                                                  |
| `map_resolution`                    | double | The map cell resolution [m]                                                                                                                                    |

## Virtual scan node

`laserscan_based_occupancy_grid_map.launch.py` loads `autoware::occupancy_grid_map::VirtualScanNode` together with the occupancy grid map node. This node converts the obstacle point cloud into the 2D laserscan that the occupancy grid map node reads from `~/input/laserscan`.

![The virtual scan node reads the obstacle point cloud in one pass and publishes the laserscan that the occupancy grid map node reads.](./image/virtual_scan_flow.svg)

The node divides the angle range into bins of `angle_increment`. Each bin holds the range of the nearest point that is inside the height limits and the range limits. A bin without such a point holds `+inf`. The node subscribes to the point cloud only while the laserscan has a subscriber.

![The virtual scan node keeps the points between the height limits, then keeps the range of the nearest point in each angle bin.](./image/virtual_scan_overview.svg)

The point cloud must be little-endian and must have the fields `x`, `y` and `z` of type `FLOAT32`. The node does not read the other fields.

### Virtual scan input

| Name                 | Type                       | Description         |
| -------------------- | -------------------------- | ------------------- |
| `~/input/pointcloud` | `sensor_msgs::PointCloud2` | obstacle pointcloud |

### Virtual scan output

| Name                 | Type                     | Description                 |
| -------------------- | ------------------------ | --------------------------- |
| `~/output/laserscan` | `sensor_msgs::LaserScan` | laserscan in `target_frame` |

### Virtual scan parameters

The default values are in `config/virtual_scan.param.yaml`.

| Name                       | Type   | Description                                                                                                                                                    |
| -------------------------- | ------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `target_frame`             | string | frame of the laserscan. The launch file sets it to the `scan_origin_frame` of the occupancy grid map node. An empty string keeps the frame of the point cloud. |
| `transform_tolerance`      | double | time to wait for the transform into `target_frame` [s]. The point cloud is dropped if the transform does not arrive in this time.                              |
| `min_height`, `max_height` | double | height limits of the points to use, in `target_frame` [m]                                                                                                      |
| `angle_min`, `angle_max`   | double | angle range of the laserscan [rad]                                                                                                                             |
| `angle_increment`          | double | angle of one bin [rad]                                                                                                                                         |
| `scan_time`                | double | value of the `scan_time` field of the laserscan [s]                                                                                                            |
| `range_min`, `range_max`   | double | range limits of the points to use [m]                                                                                                                          |
| `use_inf`                  | bool   | If this is true, a bin without a point holds `+inf`. If this is false, it holds `range_max + inf_epsilon`.                                                     |
| `inf_epsilon`              | double | value added to `range_max` for a bin without a point, if `use_inf` is false [m]                                                                                |

## Assumptions / Known limits

In several places we have modified the external code written in BSD3 license.

- occupancy_grid_map.hpp
- cost_value.hpp
- occupancy_grid_map.cpp

## (Optional) Error detection and handling

## (Optional) Performance characterization

## (Optional) References/External links

Bresenham's_line_algorithm

- <https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm>
- J. E. Bresenham, "Algorithm for computer control of a digital plotter", IBM Systems Journal, vol. 4, no. 1, pp. 25-30, 1965, DOI 10.1147/sj.41.0025

## (Optional) Future extensions / Unimplemented parts

- The update probability of the binary Bayesian filter is currently hard-coded and requires a code change to be modified.
- Since there is no special support for moving objects, the probability of existence is not increased for fast objects.

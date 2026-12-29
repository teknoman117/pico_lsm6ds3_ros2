# 9. Launch and fusion

**Owns:** `launch/imu.launch.py`, `launch/validation.launch.py`, `config/driver.yaml`,
`config/madgwick.yaml`, `rviz/validation.rviz`. **Needs:** the names and parameters of
[chapter 8](08-driver-node.md), and the package `imu_filter_madgwick`.

## `imu.launch.py`

The driver and Madgwick's filter, which adds the orientation: `imu/data_raw` in, `imu/data` out.

| Argument | Default | |
|---|---|---|
| `device` | empty | driver parameter |
| `frame_id` | `imu_link` | driver parameter |
| `stationary_source` | `imu` | driver parameter |
| `publish_tf` | `false` | filter parameter: publishes `fixed_frame` → `frame_id` |
| `fixed_frame` | `odom` | filter parameter |
| `driver_params` | `config/driver.yaml` | parameter file |
| `madgwick_params` | `config/madgwick.yaml` | parameter file |
| `namespace` | empty | of the two nodes, not of a container |
| `container` | empty | full name of a running component container |
| `driver` | `cpp` | `cpp` or `python`; nothing else is accepted |

| Node | Name | Component | Executable |
|---|---|---|---|
| C++ driver | `pico_lsm6ds3_driver` | `pico_lsm6ds3_ros2::ImuDriver` | |
| Python driver | `pico_lsm6ds3_driver` | | `driver` |
| filter | `imu_filter` | `ImuFilterMadgwickRos` | `imu_filter_madgwick_node` |

What runs where:

| `driver` | `container` | |
|---|---|---|
| `cpp` | empty | both in a new `component_container` named `imu_container`, in the root namespace |
| `cpp` | set | both loaded into it (`LoadComposableNodes`) |
| `python` | empty | two processes |
| `python` | set | the driver in its own process, the filter loaded into the container |

- Components are loaded with `use_intra_process_comms: True`.
- The parameters of a node: its file, then the arguments, which win. `device` **must** be passed as a
  string and `publish_tf` as a bool (`ParameterValue`).
- **In a namespace the files must work too.** They name the nodes without one, which matches only in the
  root namespace. So with a `namespace`, first pass the values that the file holds for the node in the
  root namespace, as a dictionary (`launch_ros.utilities.to_parameters_list`), then the file, then the
  arguments.
- All of it is in a `GroupAction` with `PushRosNamespace`.
- Which nodes there are depends on the arguments' values, so it is made in an `OpaqueFunction`.

*Why a single-threaded container is enough:* the driver reads in its own thread.

## `config/`

`driver.yaml`, under `pico_lsm6ds3_driver`: the parameters of chapter 8, with their defaults and a
comment where the values come from. Left out are `device`, `frame_id` and `stationary_source`, which are
arguments, and those that nobody needs to tune: `temperature_sensitivity`, `zero_fuzz`,
`reconnect_interval`, `publish_temperature`, `temperature_rate` and `odom_timeout`.

`madgwick.yaml`, under `imu_filter`:

| Parameter | Value | Why |
|---|---|---|
| `use_mag` | false | there is no magnetometer |
| `world_frame` | `enu` | z up |
| `gain` | 0.02 | how fast, in rad/s, the accelerometer pulls roll and pitch toward gravity. The default, 0.1, lets the robot's own acceleration tilt them. Yaw does not depend on it |
| `zeta` | 0.0 | the driver removes the bias |
| `remove_gravity_vector` | false | |
| `constant_dt` | 0.0 | the time step comes from the stamps |
| `stateless`, `publish_debug_topics`, `reverse_tf` | false | |
| `orientation_stddev` | 0.01 | |

## `validation.launch.py`

To look at the IMU alone: turn it, and the axes in RViz turn. Arguments: `device`, `frame_id`,
`stationary_source`, `rviz` (`true`). It starts

- `imu.launch.py` with `publish_tf:=true` and `fixed_frame:=odom`; `container` and `driver` can be given
  on the command line and reach it too,
- a static transform `world` → `odom`, identity (`world_to_odom`),
- RViz with `validation.rviz`, if `rviz`: fixed frame `world`, the TF axes, and the `rviz_imu_plugin`
  display of `imu/data` with box, axes and acceleration. The window's layout is free.

## Acceptance

- `ros2 launch pico_lsm6ds3_ros2 imu.launch.py` publishes `imu/data` at the driver's rate, in all four
  combinations of the table.
- With `namespace:=test`, `ros2 param get /test/imu_filter gain` is 0.02.
- `driver:=other` is refused.

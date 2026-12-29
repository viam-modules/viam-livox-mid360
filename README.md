# [`viam-livox-mid360` module](https://github.com/viam-modules/viam-livox-mid360)

This [Livox Mid-360 module](https://app.viam.com/module/viam/livox-mid360) provides a driver for the
[Livox Mid-360 LiDAR](https://www.livoxtech.com/mid-360), exposing three components:

- a [`rdk:component:camera` API](https://docs.viam.com/appendix/apis/components/camera/) that serves the point cloud (`viam:livox:mid360`), and
- a [`rdk:component:movement_sensor` API](https://docs.viam.com/appendix/apis/components/movement-sensor/) that serves the built-in IMU (`viam:livox:mid360-imu`), and
- a second `movement_sensor` that serves lidar-inertial odometry from the lidar and its IMU (`viam:livox:mid360-lio`).

> [!NOTE]
> Before configuring your components, you must [create a machine](https://docs.viam.com/cloud/machines/#add-a-new-machine).

Navigate to the [**CONFIGURE** tab](https://docs.viam.com/configure/) of your [machine](https://docs.viam.com/fleet/machines/) in the [Viam app](https://app.viam.com/).
Add camera / `viam:livox:mid360`, movement_sensor / `viam:livox:mid360-imu` and/or movement_sensor / `viam:livox:mid360-lio` to your machine.

## Configure your Mid-360 camera

Copy and paste the following attribute template into the `viam:livox:mid360` component's attributes field:

```json
{
  "sensor_ip": "192.168.1.1xx",
  "host_ip": "",
  "time_sync": "none"
}
```

## Configure your Mid-360 IMU

Copy and paste the following attribute template into the `viam:livox:mid360-imu` component's attributes field:

```json
{
  "sensor_ip": "192.168.1.1xx",
  "host_ip": "",
  "time_sync": "none"
}
```

## Configure your Mid-360 lidar-inertial odometry

Copy and paste the following attribute template into the `viam:livox:mid360-lio` component's attributes field:

```json
{
  "sensor_ip": "192.168.1.1xx",
  "host_ip": ""
}
```

It takes the attributes below as well as the ones shared by all three models:

| Name             | Type   | Inclusion | Default | Description |
|------------------|--------|-----------|---------|-------------|
| `lidar_mount`    | object | Optional  | lidar is `base_link` | The lidar in `base_link` (+X forward, +Y left, +Z up): `x`, `y`, `z` in meters and `theta`, `pitch`, `roll` in radians, with the rotation Rz(theta)·Ry(pitch)·Rx(roll), as nav-stack takes a lidar mount. |
| `imu_mount`      | object | Optional  | the built-in IMU, following `lidar_mount` | The IMU in `base_link`, the same way. Only needed for an IMU other than the lidar's own. |
| `params`         | object | Optional  | DLIO's defaults | Estimator parameters by name (see `struct Params` in `lio/native/include/lio/lio.hpp`), for example `{"voxel_res": 0.25, "crop_size": 0.5, "max_speed": 5}`. `crop_size` removes the points inside a box of that size around the lidar, which is how the robot's own body is kept out. |
| `max_imu_age_s`  | float  | Optional  | `0.5`   | Readings fail when no IMU sample came for this long. |
| `max_scan_age_s` | float  | Optional  | `2.0`   | Readings fail when no sweep was registered for this long. |

### Attributes

The following attributes are available for `viam:livox:mid360`, `viam:livox:mid360-imu` and `viam:livox:mid360-lio`:

| Name        | Type   | Inclusion    | Default | Description                                                                                              |
|-------------|--------|--------------|---------|----------------------------------------------------------------------------------------------------------|
| `sensor_ip` | string | **Required** | -       | The IP address of the Mid-360 LiDAR on your network.                                                     |
| `host_ip`   | string | Optional     | ""      | The IP address of the host interface that receives sensor data. Leave empty to auto-select.              |
| `time_sync` | string | Optional     | `none`  | Time synchronization source: `none` (device clock, relative), `ptp` (PTP master on network), or `gps`.   |
| `sleep_on_close` | bool | Optional | `true` | Put the lidar to sleep when the last Mid-360 component closes, for example when it is disabled or removed, so it stops spinning and streaming. Set the same value on both components; if they differ, the one that closes last decides. |

## Components

### Camera (`viam:livox:mid360`)

Implements `NextPointCloud()` and `Properties()`. `NextPointCloud()` returns one complete frame of
accumulated points (~20k points per frame at 10 Hz). Point coordinates are returned in meters, with
reflectivity carried as the point value. `Images()` is not implemented.

### MovementSensor (`viam:livox:mid360-imu`)

Serves the built-in IMU. `AngularVelocity()` returns gyro readings (rad/s) and `LinearAcceleration()`
returns accelerometer readings. `Position`, `LinearVelocity`, `CompassHeading`, and `Orientation` are
not supported and return the appropriate unimplemented errors.

### Lidar-inertial odometry (`viam:livox:mid360-lio`)

Registers every lidar sweep in 6 DoF against a local map of recent keyframes, with the IMU (200 Hz)
predicting the motion between sweeps and placing each point where the lidar was when it measured it.
The estimator is a port of [DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry)
(Chen, Nemiroff and Lopez, ICRA 2023; MIT license, see `lio/native/LICENSE-DLIO`) to plain C++ and
Eigen, copied from the AgiBot module and compiled into this one. It reads every IMU sample and every
point's own time inside the driver, which a consumer polling the camera and the IMU through Viam
cannot get.

Start it with the robot standing still: it calibrates the IMU's biases and gravity over the first 3 s.

- **Position**: `base_link` in the odometry frame, which is where the robot stood when the estimator
  started (+X its forward, +Y left, +Z up, aligned with gravity). It is not on the globe: `latitude`
  is y and `longitude` is x, in meters, as nav-stack reads a pose that is not georeferenced. Altitude
  is z.
- **Orientation**: the full orientation, roll and pitch included.
- **Linear velocity**: in the body's axes, +X forward, in m/s.
- **Angular velocity**: in the body's axes, in degrees per second.

There is no compass heading and no linear acceleration. A reading fails rather than report a stale
pose: while the IMU is calibrating, when the IMU or the registrations stop (`max_imu_age_s`,
`max_scan_age_s`), and while the estimator has lost track and waits to start again.

The estimator looks after itself in four ways, each shown in the status:

- **A step of the lidar's clock** (`clock.steps`). The Mid-360 counts from power on until it locks to
  a PTP or GPS source, and then its stamps jump to the time of day. The stamps go through a timeline
  that takes a step out again, so the estimator sees time running on.
- **Sweeps that come late and gaps in the IMU** (`estimator.imu_gaps`). The corrections after each
  sweep are bounded, and an IMU sample is not applied over a gap longer than `imu_max_dt` (0.5 s).
- **A runaway** (`estimator.recoveries`). A pose farther from where it was a second ago than
  `max_speed` (3 m/s) allows is undone, and the estimator carries on in the same frame. Raise
  `max_speed` for a faster robot.
- **Not finding its way back** (`lost`, `counts.restarts`). With sweeps arriving and none registered
  for 10 s, or three runaways in 10 s, readings fail and the estimator starts again from where the
  robot is once the gyro has been quiet for a second. Its frame starts over there.

The same happens when the robot moves while the IMU is calibrating, at the start or after a restart:
readings fail and the calibration starts again once the robot stands still.

`DoCommand`:

| Command | Returns |
|---------|---------|
| `{"command": "status"}` | `lost`, the estimator's counters, the worker's counts (including samples dropped because the worker fell behind), `clock`, the age of the newest IMU sample and registration, `last_sweep_span_ms` (about 100 for a healthy 10 Hz sweep), the pose, the last error and the settings. |
| `{"command": "reset"}` | Starts the estimator again from here. |

It also takes `{"command": "sleep"}` and `{"command": "wake"}`, described below, and its `status`
reports the lidar's sleep state under `lidar`. While the lidar is asleep, readings return an error
saying so.

Only one `mid360-lio` component can run in the module.

With nav-stack, point the SLAM service's `movement_sensor` at this component with
`"movement_sensor_velocity_convention": "x_forward"`.

## DoCommand: sleep and wake

All three components accept these commands. They share one lidar, so a command sent to any one of
them affects all of them.

| Command                   | Effect                                                                 |
|---------------------------|------------------------------------------------------------------------|
| `{"command": "sleep"}`    | Puts the Mid-360 in sleep mode: the motor and laser stop. The lidar stays on the network. |
| `{"command": "wake"}`     | Returns the Mid-360 to normal mode. The motor needs a few seconds to spin up before frames arrive. |
| `{"command": "status"}`   | Reports the current state without changing it.                         |

Each command returns `{"asleep": <bool>, "devices": <number of connected lidars>}`. If no lidar has
connected yet, a `sleep` is applied as soon as one does.

While the lidar is asleep, point cloud and IMU reads return an error saying so, rather than timing out
or returning stale data.

The lidar wakes again whenever the module restarts, or when every Mid-360 component is closed and
recreated (for example on a config change), because the module sets normal mode each time it finds the
lidar.

### Sleep on close

With `sleep_on_close` on (the default), the module also puts the lidar to sleep when the last Mid-360
component closes: when you disable or remove the components or the module, or when viam-server stops.
Closing waits up to a second for the lidar to confirm. If it doesn't, the error is logged and the module
shuts down anyway.

Both components are rebuilt on any config change. If only one Mid-360 component is configured, a config
change therefore sleeps the lidar and wakes it again, and point clouds pause for a few seconds while the
motor spins back up. Set `"sleep_on_close": false` to leave the lidar running when its components close.

If the module or computer crashes, the components never close and the lidar keeps running.

## Next Steps

- To test your components, expand the **TEST** section of the configuration pane or go to the [**CONTROL** tab](https://docs.viam.com/fleet/control/).
- To write code against these components, use one of the [available SDKs](https://docs.viam.com/sdks/).

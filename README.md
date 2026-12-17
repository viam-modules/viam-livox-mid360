# [`viam-livox-mid360` module](https://github.com/viam-modules/viam-livox-mid360)

This [Livox Mid-360 module](https://app.viam.com/module/viam/livox-mid360) provides a driver for the
[Livox Mid-360 LiDAR](https://www.livoxtech.com/mid-360), exposing two components:

- a [`rdk:component:camera` API](https://docs.viam.com/appendix/apis/components/camera/) that serves the point cloud (`viam:livox:mid360`), and
- a [`rdk:component:movement_sensor` API](https://docs.viam.com/appendix/apis/components/movement-sensor/) that serves the built-in IMU (`viam:livox:mid360-imu`).

> [!NOTE]
> Before configuring your components, you must [create a machine](https://docs.viam.com/cloud/machines/#add-a-new-machine).

Navigate to the [**CONFIGURE** tab](https://docs.viam.com/configure/) of your [machine](https://docs.viam.com/fleet/machines/) in the [Viam app](https://app.viam.com/).
Add camera / `viam:livox:mid360` and/or movement_sensor / `viam:livox:mid360-imu` to your machine.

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

### Attributes

The following attributes are available for both `viam:livox:mid360` and `viam:livox:mid360-imu`:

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

## DoCommand: sleep and wake

Both components accept the same commands. They share one lidar, so a command sent to either one
affects both.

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

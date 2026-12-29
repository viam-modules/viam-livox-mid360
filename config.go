package main

import "go.viam.com/rdk/resource"

var (
	cameraModel = resource.NewModel("viam", "livox", "mid360")
	imuModel    = resource.NewModel("viam", "livox", "mid360-imu")
	lioModel    = resource.NewModel("viam", "livox", "mid360-lio")
)

// Config is shared by both the camera and movement sensor components.
type Config struct {
	SensorIP string `json:"sensor_ip"`
	HostIP   string `json:"host_ip,omitempty"`
	TimeSync string `json:"time_sync,omitempty"` // "none", "ptp", "gps"
	// SleepOnClose puts the lidar to sleep when the last Mid-360 component
	// closes, for example when it is disabled or removed. Defaults to true.
	SleepOnClose *bool `json:"sleep_on_close,omitempty"`
}

// sleepOnClose reports whether to sleep the lidar on close; unset means true.
func (c *Config) sleepOnClose() bool {
	return c.SleepOnClose == nil || *c.SleepOnClose
}

func (c *Config) Validate(path string) ([]string, []string, error) {
	if c.SensorIP == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "sensor_ip")
	}
	return nil, nil, nil
}

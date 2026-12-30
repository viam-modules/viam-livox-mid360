package main

import (
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"math"

	"github.com/golang/geo/r3"
	geo "github.com/kellydunn/golang-geo"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"

	"github.com/viamrobotics/livox-mid-360/lio"
)

// Where the Mid-360's IMU sits in the lidar's point cloud frame, from the
// Mid-360 user manual. Its axes are parallel to the lidar's.
var mid360IMUInLidar = lio.Mount{X: 0.011, Y: 0.02329, Z: -0.04412}

const (
	defaultMaxIMUAgeS  = 0.5
	defaultMaxScanAgeS = 2.0
)

// LIOConfig configures the lidar-inertial odometry movement sensor.
type LIOConfig struct {
	SensorIP string `json:"sensor_ip"`
	HostIP   string `json:"host_ip,omitempty"`
	TimeSync string `json:"time_sync,omitempty"`
	// SleepOnClose is the same setting as on the camera and the IMU.
	SleepOnClose *bool `json:"sleep_on_close,omitempty"`
	// LidarMount is the lidar in base_link, and nil means the lidar is base_link.
	LidarMount *lio.Mount `json:"lidar_mount,omitempty"`
	// IMUMount is the IMU in base_link, and nil means the lidar's own IMU.
	IMUMount *lio.Mount `json:"imu_mount,omitempty"`
	// Params are the estimator's parameters by name.
	Params      map[string]float64 `json:"params,omitempty"`
	MaxIMUAgeS  *float64           `json:"max_imu_age_s,omitempty"`
	MaxScanAgeS *float64           `json:"max_scan_age_s,omitempty"`
}

func (c *LIOConfig) Validate(path string) ([]string, []string, error) {
	if c.SensorIP == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "sensor_ip")
	}
	for name, v := range map[string]*float64{"max_imu_age_s": c.MaxIMUAgeS, "max_scan_age_s": c.MaxScanAgeS} {
		if v != nil && *v <= 0 {
			return nil, nil, resource.NewConfigValidationError(path, fmt.Errorf("%s must be greater than zero", name))
		}
	}
	// some values crash the estimator at its first sweep, and a config that got through would do that on every restart
	if err := lio.CheckParams(c.Params); err != nil {
		return nil, nil, resource.NewConfigValidationError(path, err)
	}
	return nil, nil, nil
}

// transforms returns base_link <- lidar and base_link <- IMU.
func (c *LIOConfig) transforms() (lidar, imu lio.Transform) {
	lidar = lio.Identity()
	if c.LidarMount != nil {
		lidar = c.LidarMount.Transform()
	}
	if c.IMUMount != nil {
		return lidar, c.IMUMount.Transform()
	}
	// the built-in IMU moves with the lidar, so its mount follows from the lidar's
	return lidar, lidar.Mul(mid360IMUInLidar.Transform())
}

func init() {
	resource.RegisterComponent(
		movementsensor.API,
		lioModel,
		resource.Registration[movementsensor.MovementSensor, *LIOConfig]{
			Constructor: newMid360LIO,
		},
	)
}

type mid360LIO struct {
	resource.Named
	resource.AlwaysRebuild
	logger logging.Logger

	cfg          *LIOConfig
	sleepOnClose bool
	feed         *sensorFeed
	worker       *lioWorker
	maxIMUAgeS   float64
	maxScanAgeS  float64
}

func newMid360LIO(
	ctx context.Context,
	deps resource.Dependencies,
	conf resource.Config,
	logger logging.Logger,
) (movementsensor.MovementSensor, error) {
	cfg, err := resource.NativeConfig[*LIOConfig](conf)
	if err != nil {
		return nil, err
	}

	lidarT, imuT := cfg.transforms()
	build := func() (estimator, error) {
		odo, err := lio.New(cfg.Params, lidarT, imuT)
		if err != nil {
			return nil, err
		}
		return odo, nil
	}
	feed := &sensorFeed{}
	worker, err := newLioWorker(feed, build, logger)
	if err != nil {
		return nil, err
	}

	// the callbacks feed one estimator, and two would each get every sample but share the one lidar for no gain
	if !lioFeed.CompareAndSwap(nil, feed) {
		worker.odo.Close()
		return nil, errors.New("another mid360-lio component is already running in this module")
	}
	sdkCfg := &Config{SensorIP: cfg.SensorIP, HostIP: cfg.HostIP, TimeSync: cfg.TimeSync, SleepOnClose: cfg.SleepOnClose}
	if err := sdkMgr.Acquire(sdkCfg); err != nil {
		lioFeed.Store(nil)
		worker.odo.Close()
		return nil, fmt.Errorf("SDK acquire: %w", err)
	}
	worker.start()

	s := &mid360LIO{
		Named:        conf.ResourceName().AsNamed(),
		logger:       logger,
		cfg:          cfg,
		sleepOnClose: sdkCfg.sleepOnClose(),
		feed:         feed,
		worker:       worker,
		maxIMUAgeS:   defaultMaxIMUAgeS,
		maxScanAgeS:  defaultMaxScanAgeS,
	}
	if cfg.MaxIMUAgeS != nil {
		s.maxIMUAgeS = *cfg.MaxIMUAgeS
	}
	if cfg.MaxScanAgeS != nil {
		s.maxScanAgeS = *cfg.MaxScanAgeS
	}
	return s, nil
}

// freshPose returns the newest pose, or an error when the estimator has not
// started or its inputs have stopped. A consumer then notices, where a frozen
// pose would look like a robot standing still.
func freshPose(snap lioSnapshot, now, maxIMUAgeS, maxScanAgeS float64) (lio.Pose, error) {
	if snap.lost != "" {
		return lio.Pose{}, fmt.Errorf("lio lost track (%s), and it starts again once the robot stands still", snap.lost)
	}
	if !snap.status.Initialized || !snap.hasPose {
		return lio.Pose{}, errors.New("lio is starting: it calibrates the IMU for about 3 s with the robot still, then needs a sweep")
	}
	if snap.lastIMUAt < 0 || now-snap.lastIMUAt > maxIMUAgeS {
		return lio.Pose{}, fmt.Errorf("lio is stale: no IMU sample for over %.1f s", maxIMUAgeS)
	}
	if snap.lastScan < 0 || now-snap.lastScan > maxScanAgeS {
		return lio.Pose{}, fmt.Errorf("lio is stale: no registered lidar sweep for over %.1f s", maxScanAgeS)
	}
	return snap.pose, nil
}

func (s *mid360LIO) pose() (lio.Pose, error) {
	if sdkMgr.power.Asleep() {
		return lio.Pose{}, errAsleep
	}
	return freshPose(s.worker.snapshot(), s.worker.now(), s.maxIMUAgeS, s.maxScanAgeS)
}

// The pose is not on the globe. We report it the way nav-stack reads a pose
// that is not georeferenced, with latitude as y and longitude as x in meters.
func posePosition(p lio.Pose) (*geo.Point, float64) {
	return geo.NewPoint(p.Y, p.X), p.Z
}

func poseLinearVelocity(p lio.Pose) r3.Vector {
	x, y, z := p.BodyVelocity()
	return r3.Vector{X: x, Y: y, Z: z}
}

func poseAngularVelocity(p lio.Pose) spatialmath.AngularVelocity {
	const deg = 180.0 / math.Pi
	return spatialmath.AngularVelocity{X: p.WX * deg, Y: p.WY * deg, Z: p.WZ * deg}
}

func poseOrientation(p lio.Pose) spatialmath.Orientation {
	return &spatialmath.Quaternion{Real: p.QW, Imag: p.QX, Jmag: p.QY, Kmag: p.QZ}
}

// Position returns base_link in the odometry frame, which is where the robot
// stood when the estimator started.
func (s *mid360LIO) Position(ctx context.Context, extra map[string]interface{}) (*geo.Point, float64, error) {
	p, err := s.pose()
	if err != nil {
		return nil, 0, err
	}
	pt, alt := posePosition(p)
	return pt, alt, nil
}

// LinearVelocity is in the body's axes, with +X forward.
func (s *mid360LIO) LinearVelocity(ctx context.Context, extra map[string]interface{}) (r3.Vector, error) {
	p, err := s.pose()
	if err != nil {
		return r3.Vector{}, err
	}
	return poseLinearVelocity(p), nil
}

// AngularVelocity is in the body's axes, in degrees per second.
func (s *mid360LIO) AngularVelocity(ctx context.Context, extra map[string]interface{}) (spatialmath.AngularVelocity, error) {
	p, err := s.pose()
	if err != nil {
		return spatialmath.AngularVelocity{}, err
	}
	return poseAngularVelocity(p), nil
}

func (s *mid360LIO) LinearAcceleration(ctx context.Context, extra map[string]interface{}) (r3.Vector, error) {
	return r3.Vector{}, movementsensor.ErrMethodUnimplementedLinearAcceleration
}

func (s *mid360LIO) CompassHeading(ctx context.Context, extra map[string]interface{}) (float64, error) {
	return 0, movementsensor.ErrMethodUnimplementedCompassHeading
}

func (s *mid360LIO) Orientation(ctx context.Context, extra map[string]interface{}) (spatialmath.Orientation, error) {
	p, err := s.pose()
	if err != nil {
		return nil, err
	}
	return poseOrientation(p), nil
}

func (s *mid360LIO) Properties(ctx context.Context, extra map[string]interface{}) (*movementsensor.Properties, error) {
	return &movementsensor.Properties{
		PositionSupported:        true,
		LinearVelocitySupported:  true,
		AngularVelocitySupported: true,
		OrientationSupported:     true,
	}, nil
}

func (s *mid360LIO) Accuracy(ctx context.Context, extra map[string]interface{}) (*movementsensor.Accuracy, error) {
	return movementsensor.UnimplementedOptionalAccuracies(), nil
}

func (s *mid360LIO) Readings(ctx context.Context, extra map[string]interface{}) (map[string]interface{}, error) {
	// we take one pose for all of them, so they belong to the same instant
	p, err := s.pose()
	if err != nil {
		return nil, err
	}
	pt, alt := posePosition(p)
	return map[string]interface{}{
		"position":         pt,
		"altitude":         alt,
		"linear_velocity":  poseLinearVelocity(p),
		"angular_velocity": poseAngularVelocity(p),
		"orientation":      poseOrientation(p),
	}, nil
}

// asMap turns a value into the plain maps and numbers a DoCommand may return.
func asMap(v interface{}) (map[string]interface{}, error) {
	data, err := json.Marshal(v)
	if err != nil {
		return nil, err
	}
	var out map[string]interface{}
	return out, json.Unmarshal(data, &out)
}

func (s *mid360LIO) statusCommand() (map[string]interface{}, error) {
	snap := s.worker.snapshot()
	now := s.worker.now()
	out := map[string]interface{}{
		"lost":               snap.lost,
		"last_error":         snap.lastError,
		"last_sweep_span_ms": snap.lastSweepSpanS * 1000,
		"imu_age_s":          nil,
		"scan_age_s":         nil,
		"pose":               nil,
	}
	if snap.lastIMUAt >= 0 {
		out["imu_age_s"] = now - snap.lastIMUAt
	}
	if snap.lastScan >= 0 {
		out["scan_age_s"] = now - snap.lastScan
	}
	if snap.hasPose {
		p := snap.pose
		out["pose"] = map[string]interface{}{
			"stamp": p.Stamp,
			"x":     p.X, "y": p.Y, "z": p.Z,
			"qw": p.QW, "qx": p.QX, "qy": p.QY, "qz": p.QZ,
			"vx": p.VX, "vy": p.VY, "vz": p.VZ,
			"wx": p.WX, "wy": p.WY, "wz": p.WZ,
		}
	}
	for key, v := range map[string]interface{}{
		"estimator": snap.status,
		"counts":    snap.counts,
		"clock":     snap.clock,
		"settings":  s.cfg,
	} {
		m, err := asMap(v)
		if err != nil {
			return nil, err
		}
		out[key] = m
	}
	lidar, err := doPowerCommand(map[string]interface{}{"command": "status"})
	if err != nil {
		return nil, err
	}
	out["lidar"] = lidar
	return out, nil
}

func (s *mid360LIO) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	switch cmd["command"] {
	case "status":
		return s.statusCommand()
	case "reset":
		s.worker.reset()
		return map[string]interface{}{"reset": true}, nil
	case "sleep", "wake":
		return doPowerCommand(cmd)
	default:
		return nil, fmt.Errorf("unknown command %v, supported: status, reset, sleep, wake", cmd["command"])
	}
}

func (s *mid360LIO) Close(ctx context.Context) error {
	// we take the feed away first so the callbacks stop filling a queue nobody reads
	lioFeed.CompareAndSwap(s.feed, nil)
	s.worker.close()
	return sdkMgr.Release(s.sleepOnClose)
}

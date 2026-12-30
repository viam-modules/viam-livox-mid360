package main

import (
	"sync"
	"sync/atomic"
)

const (
	// two seconds of the IMU at 200 Hz
	maxQueuedIMU    = 400
	maxQueuedSweeps = 4
)

// lidarSweep is one finished frame with the device time of its first point.
type lidarSweep struct {
	stampNs uint64
	points  []pointData
}

// sensorFeed queues every IMU sample and every finished frame for the
// odometry worker. The SDK's threads push into it from the callbacks, so a
// push never waits on the worker. When the worker falls behind, the oldest
// entries are dropped and counted.
type sensorFeed struct {
	mu            sync.Mutex
	imu           []imuReading
	sweeps        []lidarSweep
	imuDropped    int
	sweepsDropped int
}

// lioFeed is the feed of the odometry sensor that is running, or nil. There
// is one lidar per module process, so there is at most one.
var lioFeed atomic.Pointer[sensorFeed]

func (f *sensorFeed) pushIMU(r imuReading) {
	f.mu.Lock()
	defer f.mu.Unlock()
	if len(f.imu) >= maxQueuedIMU {
		f.imu = f.imu[1:]
		f.imuDropped++
	}
	f.imu = append(f.imu, r)
}

// pushSweep copies the points, since the caller reuses the slice for the next
// frame.
func (f *sensorFeed) pushSweep(stampNs uint64, points []pointData) {
	sweep := lidarSweep{stampNs: stampNs, points: append([]pointData(nil), points...)}
	f.mu.Lock()
	defer f.mu.Unlock()
	if len(f.sweeps) >= maxQueuedSweeps {
		f.sweeps = f.sweeps[1:]
		f.sweepsDropped++
	}
	f.sweeps = append(f.sweeps, sweep)
}

// takeAll returns everything queued since the last call, oldest first.
func (f *sensorFeed) takeAll() ([]imuReading, []lidarSweep) {
	f.mu.Lock()
	defer f.mu.Unlock()
	imu, sweeps := f.imu, f.sweeps
	f.imu, f.sweeps = nil, nil
	return imu, sweeps
}

func (f *sensorFeed) dropped() (imu, sweeps int) {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.imuDropped, f.sweepsDropped
}

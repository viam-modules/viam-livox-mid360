// Package lio wraps a lidar-inertial odometry estimator, a port of DLIO (Chen,
// Nemiroff and Lopez, ICRA 2023) to plain C++ and Eigen that lives in native.
// It registers every lidar sweep against a local map of recent keyframes, and
// uses the IMU to predict the motion between sweeps and to place each point
// where the lidar was when it measured it.
package lio

/*
#cgo CXXFLAGS: -std=c++17 -O3 -DNDEBUG -I${SRCDIR}/native/include
#cgo CXXFLAGS: -I/usr/include/eigen3 -I/usr/local/include/eigen3 -I/opt/homebrew/include/eigen3
#cgo LDFLAGS: -lstdc++ -lm
#include <stdlib.h>

void* lio_new();
void lio_free(void* h);
int lio_set(void* h, const char* name, double value);
int lio_set_mount(void* h, const char* which, const double* T);
int lio_start(void* h);
void lio_add_imu(void* h, double t, const double* gyro, const double* accel);
int lio_add_cloud(void* h, double t_first, const float* xyz, const float* rel_times, size_t n);
void lio_pose(void* h, double* out);
void lio_lidar_pose(void* h, double* out);
void lio_status(void* h, double* out);
*/
import "C"

import (
	"errors"
	"fmt"
	"math"
	"sort"
	"strings"
	"sync"
	"unsafe"
)

// Mount is where a sensor sits in base_link (+X forward, +Y left, +Z up), in
// meters and radians, with the rotation Rz(Theta) Ry(Pitch) Rx(Roll). It is
// the convention nav-stack uses for a lidar mount.
type Mount struct {
	X     float64 `json:"x"`
	Y     float64 `json:"y"`
	Z     float64 `json:"z"`
	Theta float64 `json:"theta"`
	Pitch float64 `json:"pitch"`
	Roll  float64 `json:"roll"`
}

// Transform is a rigid transform as a row-major 4x4 matrix.
type Transform [16]float64

// Identity returns the transform that changes nothing.
func Identity() Transform {
	return Transform{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1}
}

// Mul returns the transform that applies b first and then a.
func (a Transform) Mul(b Transform) Transform {
	var out Transform
	for r := 0; r < 4; r++ {
		for c := 0; c < 4; c++ {
			for k := 0; k < 4; k++ {
				out[r*4+c] += a[r*4+k] * b[k*4+c]
			}
		}
	}
	return out
}

// Transform returns base_link <- sensor for this mount.
func (m Mount) Transform() Transform {
	cz, sz := math.Cos(m.Theta), math.Sin(m.Theta)
	cy, sy := math.Cos(m.Pitch), math.Sin(m.Pitch)
	cx, sx := math.Cos(m.Roll), math.Sin(m.Roll)
	return Transform{
		cz * cy, cz*sy*sx - sz*cx, cz*sy*cx + sz*sx, m.X,
		sz * cy, sz*sy*sx + cz*cx, sz*sy*cx - cz*sx, m.Y,
		-sy, cy * sx, cy * cx, m.Z,
		0, 0, 0, 1,
	}
}

// Pose is the estimator's state for base_link in the odometry frame, which is
// where base_link was when the estimator started, with Z along gravity.
type Pose struct {
	// Stamp is in seconds on the clock of the samples that were fed in.
	Stamp float64
	// Position in meters.
	X, Y, Z float64
	// Orientation as a unit quaternion.
	QW, QX, QY, QZ float64
	// Linear velocity in the odometry frame's axes, m/s.
	VX, VY, VZ float64
	// Angular velocity in the body's axes, rad/s.
	WX, WY, WZ float64
}

// BodyVelocity returns the linear velocity in the body's axes.
func (p Pose) BodyVelocity() (x, y, z float64) {
	// rotate by the conjugate of the orientation
	w, qx, qy, qz := p.QW, -p.QX, -p.QY, -p.QZ
	cx, cy, cz := qy*p.VZ-qz*p.VY, qz*p.VX-qx*p.VZ, qx*p.VY-qy*p.VX
	return p.VX + 2*(w*cx+qy*cz-qz*cy),
		p.VY + 2*(w*cy+qz*cx-qx*cz),
		p.VZ + 2*(w*cz+qx*cy-qy*cx)
}

// Status is what the estimator counts about its own work.
type Status struct {
	Frames            int64   `json:"frames"`
	Registered        int64   `json:"registered"`
	SkippedNoIMU      int64   `json:"skipped_no_imu"`
	SkippedFewPoints  int64   `json:"skipped_few_points"`
	SkippedStale      int64   `json:"skipped_stale"`
	BadTimeSync       int64   `json:"bad_time_sync"`
	IMUExtrapolated   int64   `json:"imu_extrapolated"`
	IMUSamples        int64   `json:"imu_samples"`
	IMUCalibrated     bool    `json:"imu_calibrated"`
	Initialized       bool    `json:"initialized"`
	Keyframes         int64   `json:"keyframes"`
	SubmapKeyframes   int64   `json:"submap_keyframes"`
	SubmapPoints      int64   `json:"submap_points"`
	SourcePoints      int64   `json:"source_points"`
	RawPoints         int64   `json:"raw_points"`
	LastFitness       float64 `json:"last_fitness"`
	LastIterations    int64   `json:"last_iterations"`
	LastCorrespond    int64   `json:"last_correspondences"`
	LastConverged     bool    `json:"last_converged"`
	LastMs            float64 `json:"last_ms"`
	TotalMs           float64 `json:"total_ms"`
	KeyframeThreshDst float64 `json:"keyframe_thresh_dist"`
	MaxCorrDist       float64 `json:"max_corr_dist"`
	KeyframesDropped  int64   `json:"keyframes_dropped"`
	IMUGaps           int64   `json:"imu_gaps"`
	IMUBad            int64   `json:"imu_bad"`
	Recoveries        int64   `json:"recoveries"`
}

// ErrClosed is returned when the estimator is used after Close.
var ErrClosed = errors.New("lio is closed")

// Lio is one estimator. Its methods may be called from several goroutines,
// and they are run one at a time.
type Lio struct {
	mu sync.Mutex
	h  unsafe.Pointer
}

// setParams sets the parameters on a handle that has not been started. The
// native side refuses a value it would crash on, such as a neighbour count of
// zero, and we pass that on as an error.
func setParams(h unsafe.Pointer, params map[string]float64) error {
	var unknown, refused []string
	for name, value := range params {
		cName := C.CString(name)
		ok := C.lio_set(h, cName, C.double(value))
		C.free(unsafe.Pointer(cName))
		switch {
		case ok == 0:
			unknown = append(unknown, name)
		case ok < 0:
			refused = append(refused, fmt.Sprintf("%s=%g", name, value))
		}
	}
	if len(unknown) > 0 {
		sort.Strings(unknown)
		return fmt.Errorf("unknown lio parameters: %s", strings.Join(unknown, ", "))
	}
	if len(refused) > 0 {
		sort.Strings(refused)
		return fmt.Errorf("lio parameters out of range: %s", strings.Join(refused, ", "))
	}
	return nil
}

// CheckParams returns an error for a parameter the estimator does not know or
// a value it cannot run with, without building an estimator.
func CheckParams(params map[string]float64) error {
	h := C.lio_new()
	defer C.lio_free(h)
	return setParams(h, params)
}

// New builds an estimator. The params are the native estimator's parameters by
// name (struct Params in native/include/lio/lio.hpp), and an unknown name or a
// value it cannot run with is an error. The two transforms are
// base_link <- lidar and base_link <- IMU.
func New(params map[string]float64, lidar, imu Transform) (*Lio, error) {
	h := C.lio_new()
	if err := setParams(h, params); err != nil {
		C.lio_free(h)
		return nil, err
	}
	for which, m := range map[string]Transform{"lidar": lidar, "imu": imu} {
		cWhich := C.CString(which)
		C.lio_set_mount(h, cWhich, (*C.double)(unsafe.Pointer(&m[0])))
		C.free(unsafe.Pointer(cWhich))
	}
	if C.lio_start(h) == 0 {
		C.lio_free(h)
		return nil, errors.New("lio failed to start")
	}
	return &Lio{h: h}, nil
}

// Close frees the estimator. Calls after it do nothing.
func (l *Lio) Close() {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.h != nil {
		C.lio_free(l.h)
		l.h = nil
	}
}

// AddIMU feeds one IMU sample: its time in seconds, the angular rate in rad/s
// and the specific force in m/s^2, both in the IMU's own axes.
func (l *Lio) AddIMU(t float64, gyro, accel [3]float64) {
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.h == nil {
		return
	}
	C.lio_add_imu(l.h, C.double(t), (*C.double)(unsafe.Pointer(&gyro[0])), (*C.double)(unsafe.Pointer(&accel[0])))
}

// AddCloud feeds one sweep in the lidar's frame and reports whether it was
// registered. The xyz slice holds three values per point in meters, and
// relTimes holds each point's time in seconds after tFirst. A nil relTimes
// means the points have no times, and the sweep is then not deskewed.
func (l *Lio) AddCloud(tFirst float64, xyz, relTimes []float32) (bool, error) {
	n := len(xyz) / 3
	if len(xyz)%3 != 0 {
		return false, errors.New("xyz must hold three values per point")
	}
	if relTimes != nil && len(relTimes) != n {
		return false, errors.New("relTimes must have one value per point")
	}
	l.mu.Lock()
	defer l.mu.Unlock()
	if l.h == nil {
		return false, ErrClosed
	}
	if n == 0 {
		return false, nil
	}
	var times *C.float
	if relTimes != nil {
		times = (*C.float)(unsafe.Pointer(&relTimes[0]))
	}
	ok := C.lio_add_cloud(l.h, C.double(tFirst), (*C.float)(unsafe.Pointer(&xyz[0])), times, C.size_t(n))
	return ok != 0, nil
}

func (l *Lio) pose(lidar bool) Pose {
	var out [17]C.double
	l.mu.Lock()
	if l.h == nil {
		l.mu.Unlock()
		return Pose{QW: 1}
	}
	if lidar {
		C.lio_lidar_pose(l.h, &out[0])
	} else {
		C.lio_pose(l.h, &out[0])
	}
	l.mu.Unlock()
	return Pose{
		Stamp: float64(out[0]),
		X:     float64(out[1]), Y: float64(out[2]), Z: float64(out[3]),
		QW: float64(out[4]), QX: float64(out[5]), QY: float64(out[6]), QZ: float64(out[7]),
		VX: float64(out[8]), VY: float64(out[9]), VZ: float64(out[10]),
		WX: float64(out[11]), WY: float64(out[12]), WZ: float64(out[13]),
	}
}

// Pose returns the newest state, which the IMU carries forward between sweeps.
func (l *Lio) Pose() Pose { return l.pose(false) }

// LidarPose returns the last sweep's registration, at that sweep's time.
func (l *Lio) LidarPose() Pose { return l.pose(true) }

// Status returns the estimator's counters.
func (l *Lio) Status() Status {
	var out [32]C.double
	l.mu.Lock()
	if l.h == nil {
		l.mu.Unlock()
		return Status{}
	}
	C.lio_status(l.h, &out[0])
	l.mu.Unlock()
	i := func(k int) int64 { return int64(out[k]) }
	f := func(k int) float64 { return float64(out[k]) }
	// the order is the one lio_status writes in native/src/capi.cpp
	return Status{
		Frames: i(0), Registered: i(1), SkippedNoIMU: i(2), SkippedFewPoints: i(3),
		SkippedStale: i(4), BadTimeSync: i(5), IMUExtrapolated: i(6), IMUSamples: i(7),
		IMUCalibrated: out[8] != 0, Initialized: out[9] != 0, Keyframes: i(10), SubmapKeyframes: i(11),
		SubmapPoints: i(12), SourcePoints: i(13), RawPoints: i(14), LastFitness: f(15),
		LastIterations: i(16), LastCorrespond: i(17), LastConverged: out[18] != 0, LastMs: f(19),
		TotalMs: f(20), KeyframeThreshDst: f(21), MaxCorrDist: f(22), KeyframesDropped: i(23),
		IMUGaps: i(24), IMUBad: i(25), Recoveries: i(26),
	}
}

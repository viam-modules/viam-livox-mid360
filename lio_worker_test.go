package main

import (
	"math"
	"strings"
	"testing"

	"go.viam.com/rdk/logging"

	"github.com/viamrobotics/livox-mid-360/lio"
)

// fakeEstimator records what it is fed and registers sweeps while register is true.
type fakeEstimator struct {
	imuTimes   []float64
	accels     [][3]float64
	cloudTimes []float64
	clouds     [][]float32
	register   bool
	calibrated bool
	recoveries int64
	closed     bool
}

func (f *fakeEstimator) AddIMU(t float64, gyro, accel [3]float64) {
	f.imuTimes = append(f.imuTimes, t)
	f.accels = append(f.accels, accel)
}

func (f *fakeEstimator) AddCloud(t float64, xyz, rel []float32) (bool, error) {
	f.cloudTimes = append(f.cloudTimes, t)
	f.clouds = append(f.clouds, xyz)
	return f.register, nil
}

func (f *fakeEstimator) Pose() lio.Pose { return lio.Pose{QW: 1, X: float64(len(f.cloudTimes))} }

func (f *fakeEstimator) Status() lio.Status {
	return lio.Status{Initialized: true, IMUCalibrated: f.calibrated, Frames: int64(len(f.cloudTimes)), Recoveries: f.recoveries}
}

func (f *fakeEstimator) Close() { f.closed = true }

// rig is a worker on a clock the test moves, with the estimators it has built.
type rig struct {
	w     *lioWorker
	feed  *sensorFeed
	built []*fakeEstimator
	now   float64
	// estimators built while this is set start out still calibrating their IMU
	calibrating bool
	// device time of the next IMU sample, in nanoseconds
	deviceNs uint64
}

func newRig(t *testing.T) *rig {
	t.Helper()
	r := &rig{feed: &sensorFeed{}, deviceNs: 50_000_000_000}
	w, err := newLioWorker(r.feed, func() (estimator, error) {
		e := &fakeEstimator{register: true, calibrated: !r.calibrating}
		r.built = append(r.built, e)
		return e, nil
	}, logging.NewTestLogger(t))
	if err != nil {
		t.Fatal(err)
	}
	w.now = func() float64 { return r.now }
	r.w = w
	return r
}

func (r *rig) odo() *fakeEstimator { return r.built[len(r.built)-1] }

// run advances the clocks by 0.1 s, in which the lidar sends twenty IMU
// samples with the given gyro rate about Z and one sweep, and steps the worker.
func (r *rig) run(gyroZ float32) {
	sweepStamp := r.deviceNs
	for i := 0; i < 20; i++ {
		r.feed.pushIMU(imuReading{GyroZ: gyroZ, AccZ: 1, Timestamp: r.deviceNs})
		r.deviceNs += 5_000_000
	}
	r.feed.pushSweep(sweepStamp, []pointData{{X: 1000, Y: 2000, Z: 3000}, {X: 4000, OffsetNs: 90_000_000}})
	r.now += 0.1
	r.w.step()
}

func TestSweepArraysLeavesOutNoReturnsAndCountsTimeFromTheFirstPointKept(t *testing.T) {
	tFirst, xyz, rel := sweepArrays(lidarSweep{
		stampNs: 7_000_000_000,
		points: []pointData{
			{OffsetNs: 0},
			{X: 1500, Y: -250, Z: 40, OffsetNs: 2_000_000},
			{OffsetNs: 3_000_000},
			{X: -3000, OffsetNs: 52_000_000},
		},
	})
	if math.Abs(tFirst-7.002) > 1e-9 {
		t.Errorf("first point at %.6f s, want 7.002", tFirst)
	}
	want := []float32{1.5, -0.25, 0.04, -3, 0, 0}
	if len(xyz) != len(want) {
		t.Fatalf("xyz = %v, want %v", xyz, want)
	}
	for i := range want {
		if xyz[i] != want[i] {
			t.Fatalf("xyz = %v, want %v", xyz, want)
		}
	}
	if len(rel) != 2 || rel[0] != 0 || math.Abs(float64(rel[1])-0.05) > 1e-6 {
		t.Errorf("point times = %v, want [0 0.05]", rel)
	}
}

func TestWorkerFeedsTheEstimatorAndKeepsItsNewestState(t *testing.T) {
	r := newRig(t)
	for i := 0; i < 5; i++ {
		r.run(0)
	}
	odo := r.odo()
	if len(odo.imuTimes) != 100 || len(odo.cloudTimes) != 5 {
		t.Fatalf("fed %d IMU samples and %d sweeps, want 100 and 5", len(odo.imuTimes), len(odo.cloudTimes))
	}
	if math.Abs(odo.imuTimes[0]-50) > 1e-9 || math.Abs(odo.cloudTimes[1]-50.1) > 1e-9 {
		t.Errorf("first IMU sample at %.4f and second sweep at %.4f, want 50 and 50.1", odo.imuTimes[0], odo.cloudTimes[1])
	}
	// the lidar reports 1 g at rest, and the estimator takes m/s^2
	if math.Abs(odo.accels[0][2]-9.80665) > 1e-6 {
		t.Errorf("acceleration fed as %v, want 9.80665 on Z", odo.accels[0])
	}
	if got := odo.clouds[0]; len(got) != 6 || got[0] != 1 || got[3] != 4 {
		t.Errorf("sweep fed as %v", got)
	}
	snap := r.w.snapshot()
	if !snap.hasPose || snap.pose.X != 5 || snap.counts.Registered != 5 || snap.counts.IMU != 100 {
		t.Errorf("snapshot: pose %+v, counts %+v", snap.pose, snap.counts)
	}
	if math.Abs(snap.lastSweepSpanS-0.09) > 1e-6 {
		t.Errorf("last sweep spanned %.4f s, want 0.09", snap.lastSweepSpanS)
	}
	if _, err := freshPose(snap, r.now, 0.5, 2); err != nil {
		t.Errorf("a fresh pose was refused: %v", err)
	}
}

func TestAStepOfTheLidarsClockDoesNotReachTheEstimator(t *testing.T) {
	r := newRig(t)
	for i := 0; i < 10; i++ {
		r.run(0)
	}
	// the lidar locks to PTP, and its stamps go from time since power on to the time of day
	r.deviceNs += 1_800_000_000_000_000_000
	for i := 0; i < 10; i++ {
		r.run(0)
	}
	odo := r.odo()
	for i := 1; i < len(odo.imuTimes); i++ {
		if d := odo.imuTimes[i] - odo.imuTimes[i-1]; math.Abs(d-0.005) > 1e-4 {
			t.Fatalf("IMU sample %d came %.6f s after the one before", i, d)
		}
	}
	for i := 1; i < len(odo.cloudTimes); i++ {
		if d := odo.cloudTimes[i] - odo.cloudTimes[i-1]; math.Abs(d-0.1) > 1e-3 {
			t.Fatalf("sweep %d came %.6f s after the one before", i, d)
		}
	}
	if snap := r.w.snapshot(); snap.clock.Steps != 1 {
		t.Errorf("clock steps = %d, want 1", snap.clock.Steps)
	}
}

func TestALostEstimatorStartsAgainOnceTheRobotStandsStill(t *testing.T) {
	r := newRig(t)
	for i := 0; i < 10; i++ {
		r.run(0.5)
	}
	first := r.odo()
	first.register = false
	// turning the whole time, so it may not start again yet
	for i := 0; i < 105; i++ {
		r.run(0.5)
	}
	snap := r.w.snapshot()
	if !strings.Contains(snap.lost, "no sweep registered") {
		t.Fatalf("lost = %q after 10 s with nothing registered", snap.lost)
	}
	if _, err := freshPose(snap, r.now, 0.5, 2); err == nil {
		t.Fatal("a pose was served while lost")
	}
	if len(r.built) != 1 {
		t.Fatal("it started again while the robot was turning")
	}
	for i := 0; i < 12; i++ {
		r.run(0)
	}
	if len(r.built) != 2 || !first.closed {
		t.Fatalf("built %d estimators, first closed = %v", len(r.built), first.closed)
	}
	snap = r.w.snapshot()
	if snap.lost != "" || snap.counts.Restarts != 1 {
		t.Fatalf("after starting again: lost = %q, restarts = %d", snap.lost, snap.counts.Restarts)
	}
	if _, err := freshPose(snap, r.now, 0.5, 2); err != nil {
		t.Errorf("no pose after starting again: %v", err)
	}
}

func TestMovingWhileTheIMUCalibratesStartsTheCalibrationAgain(t *testing.T) {
	r := newRig(t)
	r.calibrating = true
	r.w.startAgain("test")
	// the robot stands for a moment and walks on before the 3 s are over
	for i := 0; i < 5; i++ {
		r.run(0)
	}
	if snap := r.w.snapshot(); snap.lost != "" {
		t.Fatalf("lost = %q while standing still", snap.lost)
	}
	r.run(0.5)
	snap := r.w.snapshot()
	if !strings.Contains(snap.lost, "calibrating") {
		t.Fatalf("lost = %q after moving during the calibration", snap.lost)
	}
	if _, err := freshPose(snap, r.now, 0.5, 2); err == nil {
		t.Fatal("a pose was served from a calibration the robot moved in")
	}
	built := len(r.built)
	for i := 0; i < 12; i++ {
		r.run(0)
	}
	if len(r.built) != built+1 {
		t.Fatalf("built %d estimators after standing still again, want %d", len(r.built), built+1)
	}
	// this time it stands through the calibration, and moving afterwards is fine
	for i := 0; i < 30; i++ {
		r.run(0)
	}
	r.odo().calibrated = true
	for i := 0; i < 5; i++ {
		r.run(0.5)
	}
	if snap := r.w.snapshot(); snap.lost != "" || len(r.built) != built+1 {
		t.Fatalf("after a clean calibration: lost = %q, built %d", snap.lost, len(r.built))
	}
}

func TestRepeatedRunawaysCountAsLost(t *testing.T) {
	r := newRig(t)
	for i := 0; i < 10; i++ {
		r.run(0.5)
	}
	for i := 0; i < 3; i++ {
		r.odo().recoveries++
		r.run(0.5)
	}
	if snap := r.w.snapshot(); !strings.Contains(snap.lost, "ran away 3 times") {
		t.Fatalf("lost = %q after three runaways", snap.lost)
	}
}

func TestResetStartsTheEstimatorAgain(t *testing.T) {
	r := newRig(t)
	r.run(0.5)
	r.w.reset()
	r.run(0.5)
	if len(r.built) != 2 || !r.built[0].closed {
		t.Fatalf("built %d estimators after a reset", len(r.built))
	}
	if n := len(r.odo().cloudTimes); n != 1 {
		t.Errorf("the new estimator got %d sweeps, want 1", n)
	}
}

func TestAPoseIsRefusedWhenItsInputsHaveStopped(t *testing.T) {
	r := newRig(t)
	if _, err := freshPose(r.w.snapshot(), r.now, 0.5, 2); err == nil || !strings.Contains(err.Error(), "starting") {
		t.Fatalf("before any data: %v", err)
	}
	for i := 0; i < 5; i++ {
		r.run(0)
	}
	snap := r.w.snapshot()
	if _, err := freshPose(snap, r.now+0.6, 0.5, 2); err == nil || !strings.Contains(err.Error(), "no IMU sample") {
		t.Errorf("0.6 s without the IMU: %v", err)
	}
	snap.lastIMUAt = r.now + 2.5
	if _, err := freshPose(snap, r.now+2.5, 0.5, 2); err == nil || !strings.Contains(err.Error(), "no registered lidar sweep") {
		t.Errorf("2.5 s without a registered sweep: %v", err)
	}
}

func TestFeedDropsTheOldestWhenNobodyTakes(t *testing.T) {
	f := &sensorFeed{}
	for i := 0; i < maxQueuedIMU+10; i++ {
		f.pushIMU(imuReading{Timestamp: uint64(i)})
	}
	points := []pointData{{X: 1}}
	for i := 0; i < maxQueuedSweeps+2; i++ {
		f.pushSweep(uint64(i), points)
	}
	// the caller reuses its slice for the next frame
	points[0].X = 99
	imu, sweeps := f.takeAll()
	if len(imu) != maxQueuedIMU || imu[0].Timestamp != 10 {
		t.Errorf("kept %d IMU samples starting at %d", len(imu), imu[0].Timestamp)
	}
	if len(sweeps) != maxQueuedSweeps || sweeps[0].stampNs != 2 || sweeps[0].points[0].X != 1 {
		t.Errorf("kept %d sweeps starting at %d with point %+v", len(sweeps), sweeps[0].stampNs, sweeps[0].points[0])
	}
	if a, b := f.dropped(); a != 10 || b != 2 {
		t.Errorf("dropped %d IMU samples and %d sweeps, want 10 and 2", a, b)
	}
}

func TestIMUMountFollowsTheLidarsUnlessGiven(t *testing.T) {
	cfg := &LIOConfig{LidarMount: &lio.Mount{X: 1, Theta: math.Pi / 2}}
	_, imu := cfg.transforms()
	// the lidar is turned a quarter turn to the left, so the IMU's offset along the lidar's X points along base_link's Y
	if math.Abs(imu[3]-(1-0.02329)) > 1e-9 || math.Abs(imu[7]-0.011) > 1e-9 || math.Abs(imu[11]+0.04412) > 1e-9 {
		t.Errorf("IMU at (%v, %v, %v) in base_link", imu[3], imu[7], imu[11])
	}
	cfg.IMUMount = &lio.Mount{Z: 2}
	if _, imu = cfg.transforms(); imu[3] != 0 || imu[11] != 2 {
		t.Errorf("a given IMU mount was not used as it is: %v", imu)
	}
}

package main

import (
	"fmt"
	"math"
	"sync"
	"time"

	"go.viam.com/rdk/logging"

	"github.com/viamrobotics/livox-mid-360/lio"
)

const (
	// The estimator is started again after this long with sweeps arriving and
	// none registered, or after this many runaways undone within that time,
	// since it is then not finding its way back.
	lostAfterS     = 10.0
	lostRecoveries = 3
	// The estimator calibrates its IMU standing still, so a restart waits
	// until the gyro has stayed under this rate for this long.
	stillRadS = 0.12
	stillForS = 1.0
)

// estimator is the part of lio.Lio the worker uses.
type estimator interface {
	AddIMU(t float64, gyro, accel [3]float64)
	AddCloud(tFirst float64, xyz, relTimes []float32) (bool, error)
	Pose() lio.Pose
	Status() lio.Status
	Close()
}

type lioCounts struct {
	IMU           int `json:"imu"`
	Clouds        int `json:"clouds"`
	Registered    int `json:"registered"`
	Duplicates    int `json:"duplicates"`
	Errors        int `json:"errors"`
	Restarts      int `json:"restarts"`
	IMUDropped    int `json:"imu_dropped"`
	SweepsDropped int `json:"sweeps_dropped"`
}

type lioClock struct {
	Steps         int     `json:"steps"`
	LastStepS     float64 `json:"last_step_s"`
	ShiftS        float64 `json:"shift_s"`
	Gaps          int     `json:"gaps"`
	SweepsLeftOut int     `json:"sweeps_left_out"`
}

// lioSnapshot is what the worker knew at one moment. The two ages are on the
// worker's own clock, and a negative one means it has not happened yet.
type lioSnapshot struct {
	pose      lio.Pose
	hasPose   bool
	status    lio.Status
	lastIMUAt float64
	lastScan  float64
	counts    lioCounts
	clock     lioClock
	lastError string
	// why the estimate is not to be used, while it waits to start again
	lost string
	// how long the last sweep took from its first point to its last
	lastSweepSpanS float64
}

type recoveryMark struct {
	at    float64
	count int64
}

// lioWorker feeds the estimator from the sensor feed on its own goroutine and
// keeps its newest state. It also keeps the estimator going where it would
// otherwise stop for good: the device's stamps go through a Timeline, so a
// step of the device's clock does not reach it, and an estimator that has
// lost track is started again once the robot stands still.
type lioWorker struct {
	feed   *sensorFeed
	build  func() (estimator, error)
	logger logging.Logger
	// seconds on a clock that is never stepped
	now func() float64

	// only the worker's goroutine touches these
	odo               estimator
	timeline          *lio.Timeline[imuReading]
	held              []lidarSweep
	unregisteredSince float64
	recoveries        []recoveryMark
	movingAt          float64
	// whether the estimator in use has finished calibrating its IMU
	calibrated bool

	mu       sync.Mutex
	snap     lioSnapshot
	resetReq bool

	stop chan struct{}
	done chan struct{}
}

func newLioWorker(feed *sensorFeed, build func() (estimator, error), logger logging.Logger) (*lioWorker, error) {
	odo, err := build()
	if err != nil {
		return nil, err
	}
	start := time.Now()
	w := &lioWorker{
		feed:              feed,
		build:             build,
		logger:            logger,
		now:               func() float64 { return time.Since(start).Seconds() },
		odo:               odo,
		timeline:          lio.NewTimeline[imuReading](),
		unregisteredSince: -1,
		movingAt:          math.Inf(-1),
		snap:              lioSnapshot{lastIMUAt: -1, lastScan: -1},
		stop:              make(chan struct{}),
		done:              make(chan struct{}),
	}
	return w, nil
}

func (w *lioWorker) start() {
	go func() {
		defer close(w.done)
		for {
			busy := w.step()
			wait := 5 * time.Millisecond
			if busy {
				wait = 0
			}
			select {
			case <-w.stop:
				return
			case <-time.After(wait):
			}
		}
	}()
}

// close stops the goroutine and frees the estimator.
func (w *lioWorker) close() {
	close(w.stop)
	<-w.done
	w.odo.Close()
}

// reset asks the worker to start the estimator again from where the robot is.
func (w *lioWorker) reset() {
	w.mu.Lock()
	w.resetReq = true
	w.mu.Unlock()
}

func (w *lioWorker) snapshot() lioSnapshot {
	w.mu.Lock()
	defer w.mu.Unlock()
	return w.snap
}

// sweepArrays turns a frame into what the estimator takes: the time of its
// first point in seconds, the points in meters, and each point's time in
// seconds after the first. The lidar reports a direction with no return as a
// point at the origin, and those are left out.
func sweepArrays(s lidarSweep) (tFirst float64, xyz, relTimes []float32) {
	xyz = make([]float32, 0, 3*len(s.points))
	relTimes = make([]float32, 0, len(s.points))
	var firstNs uint32
	for _, p := range s.points {
		if p.X == 0 && p.Y == 0 && p.Z == 0 {
			continue
		}
		if len(relTimes) == 0 {
			firstNs = p.OffsetNs
		}
		xyz = append(xyz, float32(p.X)/1000, float32(p.Y)/1000, float32(p.Z)/1000)
		// a packet that arrives out of order can hold points from before the first one kept
		rel := (float64(p.OffsetNs) - float64(firstNs)) * 1e-9
		relTimes = append(relTimes, float32(math.Max(rel, 0)))
	}
	return float64(s.stampNs)*1e-9 + float64(firstNs)*1e-9, xyz, relTimes
}

// step feeds whatever has arrived, the IMU first and then the sweeps whose
// ends it covers. It reports whether there was anything to feed.
func (w *lioWorker) step() bool {
	w.mu.Lock()
	reset := w.resetReq
	w.resetReq = false
	w.mu.Unlock()
	if reset {
		w.startAgain("reset")
	}

	imus, sweeps := w.feed.takeAll()
	now := w.now()
	stepsBefore := w.timeline.Steps
	fed := 0
	for _, r := range imus {
		gx, gy, gz := float64(r.GyroX), float64(r.GyroY), float64(r.GyroZ)
		if gx*gx+gy*gy+gz*gz > stillRadS*stillRadS {
			w.movingAt = now
		}
		for _, s := range w.timeline.IMU(float64(r.Timestamp)*1e-9, now, r) {
			m := s.Item
			w.odo.AddIMU(s.Time,
				[3]float64{float64(m.GyroX), float64(m.GyroY), float64(m.GyroZ)},
				// the lidar reports acceleration in g
				[3]float64{float64(m.AccX) * gravityG, float64(m.AccY) * gravityG, float64(m.AccZ) * gravityG})
			fed++
		}
	}
	if w.timeline.Steps != stepsBefore {
		w.logger.Infof("lio: the lidar's clock stepped %+.3f s, and its stamps go on as one line of time", w.timeline.LastStepS)
	}
	if fed > 0 && !w.calibrated {
		w.watchCalibration(now)
	}
	if fed > 0 {
		pose := w.odo.Pose()
		w.mu.Lock()
		w.snap.pose, w.snap.hasPose = pose, true
		w.snap.lastIMUAt = now
		w.snap.counts.IMU += fed
		w.mu.Unlock()
	}

	// a sweep is placed by the IMU's timeline, so it waits while that is working out a jump
	sweeps = append(w.held, sweeps...)
	w.held = nil
	if w.timeline.Unsettled() {
		if len(sweeps) > maxQueuedSweeps {
			sweeps = sweeps[len(sweeps)-maxQueuedSweeps:]
		}
		w.held = sweeps
		sweeps = nil
	}
	for _, s := range sweeps {
		tFirst, xyz, relTimes := sweepArrays(s)
		if len(relTimes) == 0 {
			continue
		}
		t, ok := w.timeline.Cloud(tFirst)
		if !ok {
			continue
		}
		registered, err := w.odo.AddCloud(t, xyz, relTimes)
		status, pose := w.odo.Status(), w.odo.Pose()
		w.mu.Lock()
		w.snap.counts.Clouds++
		w.snap.status = status
		w.snap.pose, w.snap.hasPose = pose, true
		w.snap.lastSweepSpanS = float64(relTimes[len(relTimes)-1])
		if err != nil {
			w.snap.counts.Errors++
			w.snap.lastError = err.Error()
		}
		if registered {
			w.snap.counts.Registered++
			w.snap.lastScan = now
		}
		w.mu.Unlock()
		w.watch(now, registered, status)
	}

	imuDropped, sweepsDropped := w.feed.dropped()
	w.mu.Lock()
	w.snap.counts.Duplicates = w.timeline.Dropped
	w.snap.counts.IMUDropped, w.snap.counts.SweepsDropped = imuDropped, sweepsDropped
	w.snap.clock = lioClock{
		Steps:         w.timeline.Steps,
		LastStepS:     w.timeline.LastStepS,
		ShiftS:        w.timeline.Shift,
		Gaps:          w.timeline.Gaps,
		SweepsLeftOut: w.timeline.CloudsOff,
	}
	lost := w.snap.lost
	w.mu.Unlock()

	if lost != "" && now-w.movingAt >= stillForS {
		w.startAgain("lost track")
	}
	return len(imus) > 0 || len(sweeps) > 0
}

// watchCalibration notices a robot that moves while the estimator calibrates
// its IMU. The estimator averages the IMU for about 3 s and takes the result
// for gravity and the biases, so motion in that time leaves it with a tilted
// frame and wrong biases. We count that as lost, which starts it again once
// the robot stands still, and the new one is watched the same way.
func (w *lioWorker) watchCalibration(now float64) {
	if w.odo.Status().IMUCalibrated {
		w.calibrated = true
		return
	}
	if w.movingAt != now {
		return
	}
	w.mu.Lock()
	already := w.snap.lost != ""
	if !already {
		w.snap.lost = "the robot moved while the IMU was calibrating"
	}
	w.mu.Unlock()
	if !already {
		w.logger.Warn("lio: the robot moved while the IMU was calibrating, and it starts again once the robot stands still")
	}
}

// watch notices an estimator that is not finding its way back.
func (w *lioWorker) watch(now float64, registered bool, status lio.Status) {
	w.mu.Lock()
	lost := w.snap.lost
	w.mu.Unlock()
	if lost != "" || !status.Initialized {
		return
	}
	if registered {
		w.unregisteredSince = -1
	} else if w.unregisteredSince < 0 {
		w.unregisteredSince = now
	}
	if n := len(w.recoveries); n == 0 || w.recoveries[n-1].count != status.Recoveries {
		w.recoveries = append(w.recoveries, recoveryMark{now, status.Recoveries})
	}
	// we keep one entry from before the window, which is the count as it stood when the window began
	for len(w.recoveries) >= 2 && w.recoveries[1].at <= now-lostAfterS {
		w.recoveries = w.recoveries[1:]
	}
	why := ""
	if ranAway := status.Recoveries - w.recoveries[0].count; w.unregisteredSince >= 0 && now-w.unregisteredSince >= lostAfterS {
		why = fmt.Sprintf("no sweep registered for %.0f s", lostAfterS)
	} else if ranAway >= lostRecoveries {
		why = fmt.Sprintf("its estimate ran away %d times in %.0f s", ranAway, lostAfterS)
	}
	if why == "" {
		return
	}
	w.mu.Lock()
	w.snap.lost = why
	w.mu.Unlock()
	w.logger.Warnf("lio lost track (%s), and it starts again from here once the robot stands still", why)
}

// startAgain replaces the estimator with a fresh one. Its frame starts over
// where the robot is now.
func (w *lioWorker) startAgain(why string) {
	fresh, err := w.build()
	if err != nil {
		w.mu.Lock()
		w.snap.counts.Errors++
		w.snap.lastError = err.Error()
		w.mu.Unlock()
		w.logger.Warnf("lio could not start again: %v", err)
		return
	}
	w.odo.Close()
	w.odo = fresh
	w.timeline = lio.NewTimeline[imuReading]()
	w.held = nil
	w.unregisteredSince = -1
	w.recoveries = nil
	w.calibrated = false
	w.mu.Lock()
	w.snap.counts.Restarts++
	w.snap.pose, w.snap.hasPose = lio.Pose{}, false
	w.snap.status = lio.Status{}
	w.snap.lastScan = -1
	w.snap.lost = ""
	w.mu.Unlock()
	w.logger.Infof("lio started again (%s), and it calibrates the IMU for about 3 s with the robot still", why)
}

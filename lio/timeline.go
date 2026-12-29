package lio

import "math"

// Stamped is an item with its time on the timeline, in seconds.
type Stamped[T any] struct {
	Time float64
	Item T
}

// Timeline puts sensor stamps on one unbroken line of time, across steps of
// the clock that writes them.
//
// An estimator that integrates the IMU over the time between stamps takes a
// step of that clock for time that passed. A Mid-360 steps its clock when it
// locks to a PTP or GPS source, since until then it counts from power on. A
// step shows in two ways at once: consecutive IMU stamps are not one sample
// apart, and the stamps move against a clock that is never stepped, which is
// the monotonic time the samples were taken at. Samples that are merely
// missing show only the first way. The IMU is dense enough to place a step to
// within one sample, so we watch it and keep a shift that takes the steps out
// again, and the lidar's stamps get the same shift.
type Timeline[T any] struct {
	// A jump smaller than this is not treated as a step. Backward it is a
	// repeated sample.
	MinStepS float64
	// A few samples lost on a busy computer look the same as a small step
	// forward and are harmless taken as the gap they are, so only a larger
	// jump forward is looked at as a step.
	MinForwardStepS float64
	// This many samples in a row on the far side of a jump settle that it
	// happened.
	Confirm int

	// Shift is added to a stamp to put it on the timeline.
	Shift float64
	// Steps counts the steps of the clock that were taken out.
	Steps int
	// LastStepS is the size of the last step, positive when the clock went
	// forward.
	LastStepS float64
	// Gaps counts jumps forward that were missing samples with the clock
	// unchanged.
	Gaps int
	// Dropped counts IMU samples that were not passed on, which are repeats
	// and strays.
	Dropped int
	// CloudsOff counts sweeps left out because their stamps fit neither side
	// of a step.
	CloudsOff int

	// the last IMU sample passed on, on the timeline
	last    float64
	hasLast bool
	// the usual time between IMU samples, once known
	dt float64
	// stamp minus monotonic time, while nothing steps
	ref     float64
	pending []Stamped[T]
	// the shift before the last step, and where on the timeline that step was
	prevShift    float64
	hasPrevShift bool
	stepAt       float64
	// how far behind the newest IMU sample a sweep starts
	lag       float64
	hasLag    bool
	lastCloud float64
}

// NewTimeline returns a Timeline with the usual thresholds.
func NewTimeline[T any]() *Timeline[T] {
	return &Timeline[T]{
		MinStepS:        0.05,
		MinForwardStepS: 0.1,
		Confirm:         3,
		stepAt:          math.Inf(-1),
		lastCloud:       math.Inf(-1),
	}
}

// Unsettled is true while samples are held back because the stamps jumped and
// it is not yet clear why.
func (tl *Timeline[T]) Unsettled() bool {
	return len(tl.pending) > 0
}

func (tl *Timeline[T]) onLine(spacing float64) bool {
	// up to a few samples may be missing without it being a jump
	limit := 0.5
	if tl.dt != 0 {
		limit = 5 * tl.dt
	}
	return spacing > 0 && spacing <= math.Max(tl.MinStepS, limit)
}

func (tl *Timeline[T]) pass(stamp, mono float64) float64 {
	t := stamp + tl.Shift
	if tl.hasLast {
		spacing := t - tl.last
		if tl.dt == 0 {
			tl.dt = spacing
		} else {
			tl.dt += 0.05 * (spacing - tl.dt)
		}
		tl.ref += 0.02 * ((stamp - mono) - tl.ref)
	} else {
		tl.ref = stamp - mono
	}
	tl.last, tl.hasLast = t, true
	return t
}

// IMU takes one IMU sample with its stamp and the monotonic time it was taken
// at, and returns the samples to pass on now. That is usually the one given,
// none while a jump is being told from a stray sample, and several once it
// has been.
func (tl *Timeline[T]) IMU(stamp, mono float64, item T) []Stamped[T] {
	if !tl.hasLast {
		return []Stamped[T]{{tl.pass(stamp, mono), item}}
	}
	spacing := stamp + tl.Shift - tl.last
	if spacing > -tl.MinStepS && spacing <= 0 {
		// the same sample again
		tl.Dropped++
		return nil
	}
	if len(tl.pending) > 0 {
		// A repeat of a sample that is waiting is left out like any other
		// repeat. Taken as a break in the run, a stream that delivers every
		// sample twice would start the run over each time and never settle.
		if d := stamp - tl.pending[len(tl.pending)-1].Time; d > -tl.MinStepS && d <= 0 {
			tl.Dropped++
			return nil
		}
		if tl.onLine(stamp - tl.pending[len(tl.pending)-1].Time) {
			tl.pending = append(tl.pending, Stamped[T]{stamp, item})
			if len(tl.pending) >= tl.Confirm {
				return tl.settle(mono)
			}
			return nil
		}
		// not a run after all, so they were strays whichever line this sample is on
		tl.Dropped += len(tl.pending)
		tl.pending = nil
	}
	if tl.onLine(spacing) {
		return []Stamped[T]{{tl.pass(stamp, mono), item}}
	}
	tl.pending = []Stamped[T]{{stamp, item}}
	return nil
}

func (tl *Timeline[T]) settle(mono float64) []Stamped[T] {
	// how far the stamps jumped, since the first one past the jump was due one
	// sample after the last
	jump := tl.pending[0].Time + tl.Shift - (tl.last + tl.dt)
	// how far they moved against the clock that is not stepped
	moved := (tl.pending[len(tl.pending)-1].Time - mono) - tl.ref
	if jump < 0 || (jump >= tl.MinForwardStepS && moved > 0.5*jump) {
		tl.prevShift, tl.hasPrevShift = tl.Shift, true
		tl.stepAt = tl.last
		tl.Shift -= jump
		tl.ref += jump
		tl.Steps++
		tl.LastStepS = jump
	} else {
		// the clock is as it was, and the samples in between never came
		tl.Gaps++
	}
	out := make([]Stamped[T], 0, len(tl.pending))
	for _, p := range tl.pending {
		tl.last = p.Time + tl.Shift
		out = append(out, Stamped[T]{tl.last, p.Item})
	}
	tl.pending = nil
	return out
}

// Cloud returns a sweep's time on the timeline from the stamp of its first
// point. It returns false for a sweep to leave out, which is a repeat or one
// whose stamp fits neither side of a step.
func (tl *Timeline[T]) Cloud(stamp float64) (float64, bool) {
	t := stamp + tl.Shift
	if tl.hasLast {
		if !tl.hasLag {
			tl.lag, tl.hasLag = tl.last-t, true
		}
		want := tl.last - tl.lag
		if tl.hasPrevShift && tl.last-tl.stepAt < 10 {
			// a sweep from before the step that arrives after it belongs to the shift before
			if before := stamp + tl.prevShift; math.Abs(before-want) < math.Abs(t-want) {
				t = before
			}
		}
		if math.Abs(t-want) > 1 {
			if tl.Steps > 0 {
				tl.CloudsOff++
				return 0, false
			}
		} else {
			tl.lag += 0.1 * ((tl.last - t) - tl.lag)
		}
	}
	if t <= tl.lastCloud {
		// the same sweep again
		return 0, false
	}
	tl.lastCloud = t
	return t, true
}

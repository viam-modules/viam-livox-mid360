package lio

import (
	"math"
	"testing"
)

// a 200 Hz IMU
const dt = 0.005

func times(n int, start float64) []float64 {
	out := make([]float64, n)
	for i := range out {
		out[i] = start + dt*float64(i)
	}
	return out
}

// feed passes samples measured at the real times, stamped by a clock that is
// clock(t) ahead, and taken 2 ms after they were measured.
func feed(tl *Timeline[int], real []float64, first int, clock func(float64) float64) []Stamped[int] {
	var out []Stamped[int]
	for i, t := range real {
		out = append(out, tl.IMU(t+clock(t), t+0.002, first+i)...)
	}
	return out
}

func steady(float64) float64 { return 0 }

func near(a, b, tol float64) bool { return math.Abs(a-b) <= tol }

func checkPassed(t *testing.T, out []Stamped[int], want []float64) {
	t.Helper()
	if len(out) != len(want) {
		t.Fatalf("passed %d samples, want %d", len(out), len(want))
	}
	for i, s := range out {
		if s.Item != i || !near(s.Time, want[i], 1e-6) {
			t.Fatalf("sample %d came out as item %d at %.6f, want %.6f", i, s.Item, s.Time, want[i])
		}
	}
}

func TestSteadyStreamPassesAndRepeatIsLeftOut(t *testing.T) {
	tl := NewTimeline[int]()
	real := times(200, 100)
	checkPassed(t, feed(tl, real, 0, steady), real)
	if got := tl.IMU(real[199], real[199]+0.01, -1); got != nil {
		t.Fatalf("the newest sample again was passed on: %v", got)
	}
	if got := tl.IMU(real[198], real[199]+0.01, -1); got != nil {
		t.Fatalf("an older sample was passed on: %v", got)
	}
	if tl.Steps != 0 || tl.Dropped != 2 || tl.Unsettled() {
		t.Fatalf("steps=%d dropped=%d unsettled=%v", tl.Steps, tl.Dropped, tl.Unsettled())
	}
}

func TestStepForwardAndBackLeaveOneUnbrokenLine(t *testing.T) {
	tl := NewTimeline[int]()
	real := times(1000, 100)
	out := feed(tl, real, 0, func(t float64) float64 {
		if t >= 101 && t < 102 {
			return 5.04
		}
		return 0
	})
	checkPassed(t, out, real)
	if tl.Steps != 2 || !near(tl.LastStepS, -5.04, 1e-6) || !near(tl.Shift, 0, 1e-6) {
		t.Fatalf("steps=%d last=%.4f shift=%.4f", tl.Steps, tl.LastStepS, tl.Shift)
	}
}

// A Mid-360 that locks to PTP goes from seconds since power on to the time of
// day in one step.
func TestLockingToWallClockTimeIsOneStep(t *testing.T) {
	tl := NewTimeline[int]()
	real := times(600, 100)
	const wall = 1.8e9
	out := feed(tl, real, 0, func(t float64) float64 {
		if t >= 101 {
			return wall
		}
		return 0
	})
	if len(out) != len(real) {
		t.Fatalf("passed %d samples, want %d", len(out), len(real))
	}
	for i, s := range out {
		// the stamps are near 2e9 here, where a float64 resolves about 0.2 us
		if s.Item != i || !near(s.Time, real[i], 1e-5) {
			t.Fatalf("sample %d came out as item %d at %.6f, want %.6f", i, s.Item, s.Time, real[i])
		}
	}
	if tl.Steps != 1 || !near(tl.Shift, -wall, 1e-5) {
		t.Fatalf("steps=%d shift=%.6f", tl.Steps, tl.Shift)
	}
}

func TestSamplesPastAJumpWaitUntilItIsClear(t *testing.T) {
	tl := NewTimeline[int]()
	real := times(100, 100)
	feed(tl, real, 0, steady)
	last := real[99]
	if got := tl.IMU(last+dt-2, last+dt, 100); got != nil || !tl.Unsettled() {
		t.Fatalf("first sample past the jump: passed %v, unsettled=%v", got, tl.Unsettled())
	}
	if got := tl.IMU(last+2*dt-2, last+2*dt, 101); got != nil {
		t.Fatalf("second sample past the jump was passed on: %v", got)
	}
	out := tl.IMU(last+3*dt-2, last+3*dt, 102)
	if len(out) != 3 || tl.Unsettled() {
		t.Fatalf("passed %d samples, unsettled=%v", len(out), tl.Unsettled())
	}
	for i, s := range out {
		if s.Item != 100+i || !near(s.Time, last+float64(i+1)*dt, 1e-6) {
			t.Fatalf("held sample %d came out as item %d at %.6f", i, s.Item, s.Time)
		}
	}
	if tl.Steps != 1 || !near(tl.Shift, 2, 1e-6) {
		t.Fatalf("steps=%d shift=%.4f", tl.Steps, tl.Shift)
	}
}

func TestMissingSamplesAreAGapAndNotAStep(t *testing.T) {
	tl := NewTimeline[int]()
	real := append(times(200, 100), times(200, 101.5)...)
	checkPassed(t, feed(tl, real, 0, steady), real)
	if tl.Steps != 0 || tl.Gaps != 1 || tl.Shift != 0 {
		t.Fatalf("steps=%d gaps=%d shift=%.4f", tl.Steps, tl.Gaps, tl.Shift)
	}
}

func TestSamplesHandedOverLateInABurstAreNotAStep(t *testing.T) {
	// the reader stalled for 0.4 s and then took everything at once
	tl := NewTimeline[int]()
	real := times(400, 100)
	var out []Stamped[int]
	for i, at := range real {
		mono := at
		if at >= 100.5 && at < 100.9 {
			mono = 100.9
		}
		out = append(out, tl.IMU(at, mono, i)...)
	}
	checkPassed(t, out, real)
	if tl.Steps != 0 || tl.Gaps != 0 {
		t.Fatalf("steps=%d gaps=%d", tl.Steps, tl.Gaps)
	}
}

func TestOneStraySampleIsLeftOut(t *testing.T) {
	tl := NewTimeline[int]()
	real := times(100, 100)
	feed(tl, real, 0, steady)
	last := real[99]
	if got := tl.IMU(last-3, last+dt, -1); got != nil {
		t.Fatalf("the stray was passed on: %v", got)
	}
	out := tl.IMU(last+dt, last+dt, 100)
	if len(out) != 1 || out[0].Item != 100 || !near(out[0].Time, last+dt, 1e-6) {
		t.Fatalf("the sample after the stray: %v", out)
	}
	if tl.Steps != 0 || tl.Dropped != 1 || tl.Unsettled() {
		t.Fatalf("steps=%d dropped=%d unsettled=%v", tl.Steps, tl.Dropped, tl.Unsettled())
	}
}

func TestSweepsGetTheShiftOfTheSideOfTheStepTheyWereStampedOn(t *testing.T) {
	tl := NewTimeline[int]()
	real := times(400, 100)
	feed(tl, real[:200], 0, steady)
	// a sweep starts 0.15 s behind the IMU
	if got, ok := tl.Cloud(real[199] - 0.15); !ok || !near(got, real[199]-0.15, 1e-9) {
		t.Fatalf("the first sweep: %.6f %v", got, ok)
	}
	// The clock goes back 3 s, and the IMU has settled that when two sweeps
	// arrive, one stamped before the step and one after it.
	feed(tl, real[200:260], 200, func(float64) float64 { return -3 })
	if tl.Steps != 1 || !near(tl.Shift, 3, 1e-6) {
		t.Fatalf("steps=%d shift=%.4f", tl.Steps, tl.Shift)
	}
	before, after := real[198], real[230]
	if got, ok := tl.Cloud(before); !ok || !near(got, before, 1e-6) {
		t.Fatalf("the sweep from before the step: %.6f %v", got, ok)
	}
	if got, ok := tl.Cloud(after - 3); !ok || !near(got, after, 1e-6) {
		t.Fatalf("the sweep from after the step: %.6f %v", got, ok)
	}
	if _, ok := tl.Cloud(after - 3); ok {
		t.Fatal("the same sweep again was not left out")
	}
	if _, ok := tl.Cloud(real[259] + 40); ok || tl.CloudsOff != 1 {
		t.Fatalf("a sweep that fits neither side: ok=%v left out=%d", ok, tl.CloudsOff)
	}
}

func TestRepeatsOfSamplesThatAreWaitingDoNotKeepTheJumpUnsettled(t *testing.T) {
	// every sample is delivered twice, and half a second of them never came
	tl := NewTimeline[int]()
	real := append(times(200, 100), times(20, 101.5)...)
	var out []Stamped[int]
	for i, at := range real {
		out = append(out, tl.IMU(at, at+0.002, i)...)
		out = append(out, tl.IMU(at, at+0.002, -1)...)
	}
	checkPassed(t, out, real)
	if tl.Unsettled() || tl.Steps != 0 || tl.Gaps != 1 || tl.Dropped != len(real) {
		t.Fatalf("unsettled=%v steps=%d gaps=%d dropped=%d", tl.Unsettled(), tl.Steps, tl.Gaps, tl.Dropped)
	}
}

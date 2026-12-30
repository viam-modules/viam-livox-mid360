package lio

import (
	"math"
	"math/rand"
	"testing"
)

// The tests drive the estimator with a simulated Mid-360: a box room with
// furniture is ray-cast by a lidar riding a known smooth path, still for 4 s
// so the IMU calibrates and then moving and turning, with an IMU that has
// bias and noise.

const gravity = 9.80665

type vec [3]float64
type mat [3][3]float64

type box struct{ lo, hi vec }

var (
	room      = box{vec{-7, -5, 0}, vec{7, 5, 3.2}}
	furniture = []box{
		{vec{-3, 2.6, 0}, vec{-2.4, 3.2, 3.2}},
		{vec{2, -3.1, 0}, vec{2.5, -2.6, 3.2}},
		{vec{4, 2, 0}, vec{5.5, 3, 0.9}},
		{vec{-5, -3.5, 0}, vec{-4, -2, 1.4}},
		{vec{0.5, 3.2, 0}, vec{1, 3.7, 2}},
		{vec{-1.5, -4, 0}, vec{-0.5, -3.4, 1.1}},
	}
)

func (m mat) mulVec(v vec) vec {
	var out vec
	for r := 0; r < 3; r++ {
		out[r] = m[r][0]*v[0] + m[r][1]*v[1] + m[r][2]*v[2]
	}
	return out
}

func (m mat) mul(o mat) mat {
	var out mat
	for r := 0; r < 3; r++ {
		for c := 0; c < 3; c++ {
			for k := 0; k < 3; k++ {
				out[r][c] += m[r][k] * o[k][c]
			}
		}
	}
	return out
}

func (m mat) transpose() mat {
	var out mat
	for r := 0; r < 3; r++ {
		for c := 0; c < 3; c++ {
			out[r][c] = m[c][r]
		}
	}
	return out
}

func add(a, b vec) vec { return vec{a[0] + b[0], a[1] + b[1], a[2] + b[2]} }
func sub(a, b vec) vec { return vec{a[0] - b[0], a[1] - b[1], a[2] - b[2]} }
func norm(a vec) float64 {
	return math.Sqrt(a[0]*a[0] + a[1]*a[1] + a[2]*a[2])
}

func rotation(yaw, pitch, roll float64) mat {
	t := Mount{Theta: yaw, Pitch: pitch, Roll: roll}.Transform()
	return mat{{t[0], t[1], t[2]}, {t[4], t[5], t[6]}, {t[8], t[9], t[10]}}
}

func transformParts(t Transform) (mat, vec) {
	return mat{{t[0], t[1], t[2]}, {t[4], t[5], t[6]}, {t[8], t[9], t[10]}}, vec{t[3], t[7], t[11]}
}

// truth is base_link's pose at a time. It stands still until 4 s and then
// starts moving with no jump in velocity or acceleration.
func truth(t float64) (vec, mat) {
	s := math.Max(t-4, 0)
	tau := s - 1
	if s < 2 {
		tau = s*s*s/4 - s*s*s*s/16
	}
	p := vec{
		3 * math.Sin(0.22*tau),
		2 * math.Sin(0.15*tau) * math.Cos(0.05*tau),
		0.03 * math.Sin(1.7*tau),
	}
	return p, rotation(0.9*math.Sin(0.25*tau)+0.15*tau, 0.04*math.Sin(1.1*tau), 0.03*math.Sin(1.3*tau+0.5))
}

// slab returns where a ray enters and leaves a box along its length.
func slab(b box, o, d vec) (near, far float64) {
	near, far = math.Inf(-1), math.Inf(1)
	for k := 0; k < 3; k++ {
		if d[k] == 0 {
			if o[k] < b.lo[k] || o[k] > b.hi[k] {
				return 1, 0
			}
			continue
		}
		a, c := (b.lo[k]-o[k])/d[k], (b.hi[k]-o[k])/d[k]
		near, far = math.Max(near, math.Min(a, c)), math.Min(far, math.Max(a, c))
	}
	return near, far
}

// raycast returns the distance along a unit ray from inside the room to the
// first surface.
func raycast(o, d vec) float64 {
	_, best := slab(room, o, d)
	for _, b := range furniture {
		if near, far := slab(b, o, d); near <= far && near > 0 && near < best {
			best = near
		}
	}
	return best
}

type imuSample struct {
	t           float64
	gyro, accel [3]float64
}

type sweep struct {
	t        float64
	xyz, rel []float32
}

const sweepS = 0.095

// simulate makes the IMU samples at 200 Hz and the sweeps at 10 Hz. A sweep
// covers the Mid-360's view, all the way round and from 7 degrees below the
// horizon to 52 above, with every point measured from where the lidar was at
// that point's own time.
func simulate(tEnd float64, lidar, imu Transform, rng *rand.Rand) ([]imuSample, []sweep) {
	rLidar, tLidar := transformParts(lidar)
	rIMU, tIMU := transformParts(imu)
	gyroBias, accelBias := vec{0.004, -0.006, 0.008}, vec{0.05, -0.03, 0.04}

	var samples []imuSample
	const h = 1e-3
	for t := 0.0013; t < tEnd+0.5; t += 0.005 {
		p0, r0 := truth(t - h)
		p1, r1 := truth(t)
		p2, r2 := truth(t + h)
		// the body's angular rate from how the orientation changed across the sample
		dR := r0.transpose().mul(r2)
		wBody := vec{(dR[2][1] - dR[1][2]) / (4 * h), (dR[0][2] - dR[2][0]) / (4 * h), (dR[1][0] - dR[0][1]) / (4 * h)}
		i0, i1, i2 := add(p0, r0.mulVec(tIMU)), add(p1, r1.mulVec(tIMU)), add(p2, r2.mulVec(tIMU))
		var aWorld vec
		for k := 0; k < 3; k++ {
			aWorld[k] = (i2[k] - 2*i1[k] + i0[k]) / (h * h)
		}
		aWorld[2] += gravity
		force := r1.mul(rIMU).transpose().mulVec(aWorld)
		rate := rIMU.transpose().mulVec(wBody)
		var s imuSample
		s.t = t
		for k := 0; k < 3; k++ {
			s.gyro[k] = rate[k] + gyroBias[k] + rng.NormFloat64()*0.003
			s.accel[k] = force[k] + accelBias[k] + rng.NormFloat64()*0.03
		}
		samples = append(samples, s)
	}

	var sweeps []sweep
	const n = 12000
	for t0 := 0.05; t0 < tEnd; t0 += 0.1 {
		s := sweep{t: t0}
		for i := 0; i < n; i++ {
			rel := sweepS * float64(i) / n
			az := rng.Float64() * 2 * math.Pi
			el := (-7 + 59*rng.Float64()) * math.Pi / 180
			d := vec{math.Cos(el) * math.Cos(az), math.Cos(el) * math.Sin(az), math.Sin(el)}
			p, r := truth(t0 + rel)
			dist := raycast(add(p, r.mulVec(tLidar)), r.mul(rLidar).mulVec(d))
			if math.IsInf(dist, 0) || dist > 40 {
				continue
			}
			dist += rng.NormFloat64() * 0.01
			s.xyz = append(s.xyz, float32(d[0]*dist), float32(d[1]*dist), float32(d[2]*dist))
			s.rel = append(s.rel, float32(rel))
		}
		sweeps = append(sweeps, s)
	}
	return samples, sweeps
}

func quatMat(p Pose) mat {
	w, x, y, z := p.QW, p.QX, p.QY, p.QZ
	return mat{
		{1 - 2*(y*y+z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)},
		{2 * (x*y + z*w), 1 - 2*(x*x+z*z), 2 * (y*z - x*w)},
		{2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2*(x*x+y*y)},
	}
}

func TestFollowsASimulatedMid360(t *testing.T) {
	// the lidar sits half a meter up, turned a little, with its own IMU inside it
	lidar := Mount{X: 0.1, Z: 0.5, Theta: 0.3, Pitch: 0.05}.Transform()
	imu := lidar.Mul(Mount{X: 0.011, Y: 0.02329, Z: -0.04412}.Transform())
	samples, sweeps := simulate(20, lidar, imu, rand.New(rand.NewSource(1)))

	odo, err := New(nil, lidar, imu)
	if err != nil {
		t.Fatal(err)
	}
	defer odo.Close()

	var p0e, p0t vec
	var r0e, r0t mat
	first := true
	var worstM, worstDeg float64
	k := 0
	for _, s := range sweeps {
		for ; k < len(samples) && samples[k].t <= s.t+sweepS+0.01; k++ {
			odo.AddIMU(samples[k].t, samples[k].gyro, samples[k].accel)
		}
		ok, err := odo.AddCloud(s.t, s.xyz, s.rel)
		if err != nil {
			t.Fatal(err)
		}
		if !ok {
			continue
		}
		est := odo.LidarPose()
		pe, re := vec{est.X, est.Y, est.Z}, quatMat(est)
		pt, rt := truth(est.Stamp)
		if first {
			p0e, r0e, p0t, r0t, first = pe, re, pt, rt, false
			continue
		}
		// each pose relative to its own first one, since the odometry frame starts where the robot stood
		moved := sub(r0e.transpose().mulVec(sub(pe, p0e)), r0t.transpose().mulVec(sub(pt, p0t)))
		worstM = math.Max(worstM, norm(moved))
		rel := r0e.transpose().mul(re).transpose().mul(r0t.transpose().mul(rt))
		cos := math.Max(-1, math.Min(1, (rel[0][0]+rel[1][1]+rel[2][2]-1)/2))
		worstDeg = math.Max(worstDeg, math.Acos(cos)*180/math.Pi)
	}

	status := odo.Status()
	if !status.Initialized || !status.IMUCalibrated {
		t.Fatalf("the estimator did not start: %+v", status)
	}
	if status.Registered*10 < status.Frames*8 {
		t.Fatalf("registered %d of %d sweeps", status.Registered, status.Frames)
	}
	t.Logf("registered %d of %d sweeps, worst error %.3f m and %.2f deg, %.1f ms per sweep, %d keyframes",
		status.Registered, status.Frames, worstM, worstDeg, status.TotalMs/float64(status.Frames), status.Keyframes)
	if worstM > 0.15 || worstDeg > 2 {
		t.Fatalf("the estimate left the true path by %.3f m and %.2f deg", worstM, worstDeg)
	}

	// the newest state is the registration carried on by the IMU, so it ends near where the robot is
	end := odo.Pose()
	pt, _ := truth(end.Stamp)
	moved := sub(r0e.transpose().mulVec(sub(vec{end.X, end.Y, end.Z}, p0e)), r0t.transpose().mulVec(sub(pt, p0t)))
	if norm(moved) > 0.2 {
		t.Fatalf("the newest state is %.3f m from the true pose", norm(moved))
	}
}

func TestUnknownParameterIsAnError(t *testing.T) {
	if _, err := New(map[string]float64{"voxel_res": 0.3, "no_such_thing": 1}, Identity(), Identity()); err == nil {
		t.Fatal("an unknown parameter was accepted")
	}
}

func TestValuesTheEstimatorWouldCrashOnAreRefused(t *testing.T) {
	for name, value := range map[string]float64{
		"submap_knn":             0,
		"submap_kcv":             0,
		"submap_kcc":             -1,
		"gicp_k_correspondences": 1,
		"imu_buffer_size":        -1,
		"voxel_res":              math.NaN(),
	} {
		params := map[string]float64{name: value}
		if err := CheckParams(params); err == nil {
			t.Errorf("CheckParams accepted %s=%v", name, value)
		}
		if odo, err := New(params, Identity(), Identity()); err == nil {
			odo.Close()
			t.Errorf("New accepted %s=%v", name, value)
		}
	}
	if err := CheckParams(map[string]float64{"submap_knn": 5, "voxel_res": 0.3, "max_speed": 0}); err != nil {
		t.Errorf("good values were refused: %v", err)
	}
}

func TestASweepWithoutATimeIsSkipped(t *testing.T) {
	odo, err := New(nil, Identity(), Identity())
	if err != nil {
		t.Fatal(err)
	}
	defer odo.Close()
	nan := float32(math.NaN())
	// an exception on the C++ side would end the test process here
	if ok, err := odo.AddCloud(math.NaN(), []float32{1, 2, 3, 4, 5, 6}, []float32{0, 0.01}); ok || err != nil {
		t.Fatalf("a sweep with no start time: registered=%v err=%v", ok, err)
	}
	if ok, err := odo.AddCloud(1, []float32{1, 2, 3, 4, 5, 6}, []float32{nan, nan}); ok || err != nil {
		t.Fatalf("a sweep whose points have no times: registered=%v err=%v", ok, err)
	}
}

func TestCallsAfterCloseDoNothing(t *testing.T) {
	odo, err := New(nil, Identity(), Identity())
	if err != nil {
		t.Fatal(err)
	}
	odo.Close()
	odo.Close()
	odo.AddIMU(1, [3]float64{}, [3]float64{0, 0, gravity})
	if _, err := odo.AddCloud(1, []float32{1, 2, 3}, nil); err != ErrClosed {
		t.Fatalf("AddCloud after Close returned %v", err)
	}
	if got := odo.Pose(); got.QW != 1 {
		t.Fatalf("Pose after Close: %+v", got)
	}
}

func TestBodyVelocityTurnsWorldVelocityIntoTheBodysAxes(t *testing.T) {
	// facing +Y and moving along +Y is moving forward
	h := math.Sqrt(0.5)
	x, y, z := Pose{QW: h, QZ: h, VY: 2}.BodyVelocity()
	if math.Abs(x-2) > 1e-9 || math.Abs(y) > 1e-9 || math.Abs(z) > 1e-9 {
		t.Fatalf("body velocity = (%v, %v, %v), want (2, 0, 0)", x, y, z)
	}
}

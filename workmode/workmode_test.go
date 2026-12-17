package workmode

import (
	"errors"
	"reflect"
	"strings"
	"sync"
	"testing"
	"time"
)

type sent struct {
	handle uint32
	mode   Mode
}

// fakeLidars records every work mode sent, and the mode each device is in.
type fakeLidars struct {
	mu    sync.Mutex
	log   []sent
	modes map[uint32]Mode
	fail  map[uint32]error
}

func newFakeLidars() *fakeLidars {
	return &fakeLidars{modes: make(map[uint32]Mode), fail: make(map[uint32]error)}
}

func (f *fakeLidars) set(handle uint32, mode Mode) error {
	f.mu.Lock()
	defer f.mu.Unlock()
	if err := f.fail[handle]; err != nil {
		return err
	}
	f.log = append(f.log, sent{handle, mode})
	f.modes[handle] = mode
	return nil
}

func (f *fakeLidars) mode(handle uint32) Mode {
	f.mu.Lock()
	defer f.mu.Unlock()
	return f.modes[handle]
}

func (f *fakeLidars) sent() []sent {
	f.mu.Lock()
	defer f.mu.Unlock()
	return append([]sent(nil), f.log...)
}

func TestConnectedStartsAwake(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)

	if err := c.Connected(7); err != nil {
		t.Fatal(err)
	}
	if got := lidars.mode(7); got != Normal {
		t.Fatalf("device mode = %v, want normal", got)
	}
	if c.Asleep() {
		t.Fatal("new controller reports asleep")
	}
}

func TestSleepThenWake(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	mustConnect(t, c, 2)

	n, err := c.Sleep()
	if err != nil || n != 2 {
		t.Fatalf("Sleep() = %d, %v; want 2, nil", n, err)
	}
	if !c.Asleep() || lidars.mode(1) != Sleep || lidars.mode(2) != Sleep {
		t.Fatalf("after sleep: asleep=%v modes=%v %v", c.Asleep(), lidars.mode(1), lidars.mode(2))
	}

	n, err = c.Wake()
	if err != nil || n != 2 {
		t.Fatalf("Wake() = %d, %v; want 2, nil", n, err)
	}
	if c.Asleep() || lidars.mode(1) != Normal || lidars.mode(2) != Normal {
		t.Fatalf("after wake: asleep=%v modes=%v %v", c.Asleep(), lidars.mode(1), lidars.mode(2))
	}
}

// The lidar keeps its work mode when the module process exits. A restarted
// module has a new Controller, which must wake the lidar when it finds it.
func TestModuleRestartWakesSleepingLidar(t *testing.T) {
	lidars := newFakeLidars()

	before := New(lidars.set, nil)
	mustConnect(t, before, 1)
	if _, err := before.Sleep(); err != nil {
		t.Fatal(err)
	}
	if lidars.mode(1) != Sleep {
		t.Fatal("lidar did not go to sleep")
	}

	// module process restarts; the lidar is still asleep
	after := New(lidars.set, nil)
	if after.Asleep() {
		t.Fatal("restarted controller starts asleep")
	}
	mustConnect(t, after, 1)
	if got := lidars.mode(1); got != Normal {
		t.Fatalf("after restart, lidar mode = %v, want normal", got)
	}
}

// When every component is closed (for example on reconfigure) the SDK is
// shut down and Reset is called. The next SDK session must wake the lidar.
func TestResetWakesOnNextConnect(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	if _, err := c.Sleep(); err != nil {
		t.Fatal(err)
	}

	c.Reset()
	if c.Asleep() || c.Devices() != 0 {
		t.Fatalf("after reset: asleep=%v devices=%d", c.Asleep(), c.Devices())
	}

	// a wake with no devices must not reach the forgotten handle
	if n, err := c.Wake(); err != nil || n != 0 {
		t.Fatalf("Wake() after reset = %d, %v; want 0, nil", n, err)
	}
	if got := lidars.mode(1); got != Sleep {
		t.Fatalf("forgotten device was sent a command: mode = %v", got)
	}

	mustConnect(t, c, 1)
	if got := lidars.mode(1); got != Normal {
		t.Fatalf("after reconnect, lidar mode = %v, want normal", got)
	}
}

// A sleep asked for before the lidar is found applies once it connects.
func TestSleepBeforeConnect(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)

	n, err := c.Sleep()
	if err != nil || n != 0 {
		t.Fatalf("Sleep() = %d, %v; want 0, nil", n, err)
	}
	mustConnect(t, c, 3)
	if got := lidars.mode(3); got != Sleep {
		t.Fatalf("lidar mode = %v, want sleep", got)
	}
}

// A lidar that reconnects in the same session while asleep stays asleep.
func TestReconnectWhileAsleepStaysAsleep(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	if _, err := c.Sleep(); err != nil {
		t.Fatal(err)
	}

	mustConnect(t, c, 1)
	if got := lidars.mode(1); got != Sleep {
		t.Fatalf("lidar mode = %v, want sleep", got)
	}
	if c.Devices() != 1 {
		t.Fatalf("devices = %d, want 1", c.Devices())
	}
}

func TestSendFailureIsReported(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	mustConnect(t, c, 2)

	boom := errors.New("boom")
	lidars.fail[2] = boom

	n, err := c.Sleep()
	if n != 2 {
		t.Fatalf("Sleep() devices = %d, want 2", n)
	}
	if !errors.Is(err, boom) || !strings.Contains(err.Error(), "device 2") {
		t.Fatalf("Sleep() error = %v, want it to wrap boom and name device 2", err)
	}
	// the device that worked still went to sleep
	if lidars.mode(1) != Sleep {
		t.Fatalf("device 1 mode = %v, want sleep", lidars.mode(1))
	}
	if !c.Asleep() {
		t.Fatal("controller should still be asleep so reads are refused")
	}
}

func TestOnChangeRunsBeforeSend(t *testing.T) {
	lidars := newFakeLidars()
	var events []string
	c := New(func(h uint32, m Mode) error {
		events = append(events, "send "+m.String())
		return lidars.set(h, m)
	}, func(m Mode) {
		events = append(events, "change "+m.String())
	})
	mustConnect(t, c, 1)
	events = nil

	if _, err := c.Sleep(); err != nil {
		t.Fatal(err)
	}
	if _, err := c.Wake(); err != nil {
		t.Fatal(err)
	}
	want := []string{"change sleep", "send sleep", "change normal", "send normal"}
	if !reflect.DeepEqual(events, want) {
		t.Fatalf("events = %v, want %v", events, want)
	}
}

func TestHandleCommand(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)

	resp, err := c.HandleCommand(map[string]interface{}{"command": "sleep"})
	if err != nil {
		t.Fatal(err)
	}
	if want := map[string]interface{}{"asleep": true, "devices": 1}; !reflect.DeepEqual(resp, want) {
		t.Fatalf("sleep response = %v, want %v", resp, want)
	}

	resp, err = c.HandleCommand(map[string]interface{}{"command": "status"})
	if err != nil || resp["asleep"] != true {
		t.Fatalf("status = %v, %v; want asleep", resp, err)
	}

	resp, err = c.HandleCommand(map[string]interface{}{"command": "wake"})
	if err != nil || resp["asleep"] != false || lidars.mode(1) != Normal {
		t.Fatalf("wake = %v, %v, mode %v; want awake", resp, err, lidars.mode(1))
	}

	// status sends nothing to the device
	before := len(lidars.sent())
	if _, err := c.HandleCommand(map[string]interface{}{"command": "status"}); err != nil {
		t.Fatal(err)
	}
	if len(lidars.sent()) != before {
		t.Fatal("status sent a command to the device")
	}
}

func TestHandleCommandRejectsBadInput(t *testing.T) {
	c := New(newFakeLidars().set, nil)
	for _, cmd := range []map[string]interface{}{
		{},
		{"command": 5},
		{"command": "reboot"},
	} {
		if _, err := c.HandleCommand(cmd); err == nil {
			t.Errorf("HandleCommand(%v) returned no error", cmd)
		}
	}
	if c.Asleep() {
		t.Fatal("bad command changed state")
	}
}

// Sleep, wake and connects from different goroutines must leave every device
// in the mode the controller reports. Run with -race.
func TestConcurrentUse(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)

	var wg sync.WaitGroup
	for i := 0; i < 50; i++ {
		wg.Add(3)
		go func() { defer wg.Done(); _, _ = c.Sleep() }()
		go func() { defer wg.Done(); _, _ = c.Wake() }()
		go func(h uint32) { defer wg.Done(); _ = c.Connected(h) }(uint32(i % 4))
	}
	wg.Wait()

	want := Normal
	if c.Asleep() {
		want = Sleep
	}
	for h := uint32(0); h < 4; h++ {
		if got := lidars.mode(h); got != want {
			t.Errorf("device %d mode = %v, controller wants %v", h, got, want)
		}
	}
}

// On close the lidar is put to sleep, and the next session wakes it.
func TestShutdownSleepsEveryDevice(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	mustConnect(t, c, 2)

	if err := c.Shutdown(true, lidars.set); err != nil {
		t.Fatal(err)
	}
	if lidars.mode(1) != Sleep || lidars.mode(2) != Sleep {
		t.Fatalf("after shutdown: modes = %v %v, want sleep", lidars.mode(1), lidars.mode(2))
	}
	if c.Asleep() || c.Devices() != 0 {
		t.Fatalf("after shutdown: asleep=%v devices=%d, want awake with none", c.Asleep(), c.Devices())
	}

	// the next SDK session finds the lidar and wakes it
	mustConnect(t, c, 1)
	if got := lidars.mode(1); got != Normal {
		t.Fatalf("after reconnect, lidar mode = %v, want normal", got)
	}
}

// With sleep_on_close false, closing leaves the lidar running.
func TestShutdownWithoutSleepSendsNothing(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	before := len(lidars.sent())

	if err := c.Shutdown(false, lidars.set); err != nil {
		t.Fatal(err)
	}
	if len(lidars.sent()) != before || lidars.mode(1) != Normal {
		t.Fatalf("shutdown without sleep sent a command: mode = %v", lidars.mode(1))
	}
	if c.Devices() != 0 {
		t.Fatalf("devices = %d, want 0", c.Devices())
	}
}

func TestShutdownReportsFailures(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)
	mustConnect(t, c, 2)

	boom := errors.New("no reply")
	lidars.fail[1] = boom

	err := c.Shutdown(true, lidars.set)
	if !errors.Is(err, boom) || !strings.Contains(err.Error(), "device 1") {
		t.Fatalf("Shutdown error = %v, want it to wrap the failure and name device 1", err)
	}
	if lidars.mode(2) != Sleep {
		t.Fatalf("device 2 mode = %v, want sleep despite device 1 failing", lidars.mode(2))
	}
	if c.Devices() != 0 {
		t.Fatalf("devices = %d, want 0 even after a failure", c.Devices())
	}
}

// Shutdown waits on each device without holding the lock, so an SDK callback
// arriving meanwhile is not stuck behind it.
func TestShutdownDoesNotHoldLockWhileSending(t *testing.T) {
	lidars := newFakeLidars()
	c := New(lidars.set, nil)
	mustConnect(t, c, 1)

	done := make(chan error, 1)
	go func() {
		done <- c.Shutdown(true, func(h uint32, m Mode) error {
			_ = c.Devices() // deadlocks if Shutdown holds the lock
			return lidars.set(h, m)
		})
	}()
	select {
	case err := <-done:
		if err != nil {
			t.Fatal(err)
		}
	case <-time.After(2 * time.Second):
		t.Fatal("Shutdown held the lock while sending")
	}
}

func mustConnect(t *testing.T, c *Controller, handle uint32) {
	t.Helper()
	if err := c.Connected(handle); err != nil {
		t.Fatal(err)
	}
}

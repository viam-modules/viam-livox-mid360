// Package workmode tracks whether the lidar should be asleep or running, and
// sends that work mode to every connected device.
//
// It knows nothing about the Livox SDK: the caller gives it a function that
// sends one work mode to one device. That keeps it testable without the SDK
// or a lidar.
package workmode

import (
	"errors"
	"fmt"
	"sort"
	"sync"
)

// Mode is the work mode to put a device in.
type Mode int

const (
	// Normal spins the motor and streams point cloud and IMU data.
	Normal Mode = iota + 1
	// Sleep stops the motor and laser. The device stays on the network and
	// can be woken by setting Normal again.
	Sleep
)

func (m Mode) String() string {
	switch m {
	case Normal:
		return "normal"
	case Sleep:
		return "sleep"
	default:
		return fmt.Sprintf("Mode(%d)", int(m))
	}
}

// SetFunc sends a work mode to one device. It should not block for long: it
// is called while the Controller holds its lock.
type SetFunc func(handle uint32, mode Mode) error

// Controller holds the work mode the user asked for and applies it to each
// device, including devices that connect later.
//
// A new Controller starts awake. The module makes a new one each time it
// starts, and calls Reset when the SDK is shut down. So a lidar left asleep
// is woken again when the module restarts and finds it.
type Controller struct {
	set SetFunc
	// onChange, if set, runs before a sleep or wake is sent, so the caller can
	// drop data buffered before the change.
	onChange func(Mode)

	mu      sync.Mutex
	handles map[uint32]struct{}
	asleep  bool
}

// New returns an awake Controller with no devices.
func New(set SetFunc, onChange func(Mode)) *Controller {
	return &Controller{
		set:      set,
		onChange: onChange,
		handles:  make(map[uint32]struct{}),
	}
}

// Connected records a device and sends it the current mode: Normal unless
// the user asked for sleep.
func (c *Controller) Connected(handle uint32) error {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.handles[handle] = struct{}{}
	return c.send(handle, c.mode())
}

// Sleep puts every connected device to sleep, and any device that connects
// later. It returns how many devices it sent the command to.
func (c *Controller) Sleep() (int, error) {
	return c.switchTo(Sleep)
}

// Wake sets every connected device back to Normal. It returns how many
// devices it sent the command to.
func (c *Controller) Wake() (int, error) {
	return c.switchTo(Normal)
}

// Asleep reports whether the user has asked for sleep.
func (c *Controller) Asleep() bool {
	c.mu.Lock()
	defer c.mu.Unlock()
	return c.asleep
}

// Devices returns how many devices have connected.
func (c *Controller) Devices() int {
	c.mu.Lock()
	defer c.mu.Unlock()
	return len(c.handles)
}

// Reset forgets every device and goes back to awake. Call it when the SDK is
// shut down: the next SDK session finds the devices again and wakes them.
func (c *Controller) Reset() {
	c.mu.Lock()
	defer c.mu.Unlock()
	c.handles = make(map[uint32]struct{})
	c.asleep = false
}

// Shutdown is called when the SDK is about to be shut down. If sleep is true
// it sends Sleep to every connected device with set, which should wait until
// the device confirms: the SDK drops anything still queued when it shuts down.
// It then forgets every device and goes back to awake, like Reset.
//
// The lock is not held while sending, so an SDK callback that arrives
// meanwhile never waits behind a slow device.
func (c *Controller) Shutdown(sleep bool, set SetFunc) error {
	c.mu.Lock()
	handles := c.sortedHandles()
	c.handles = make(map[uint32]struct{})
	c.asleep = false
	c.mu.Unlock()

	if !sleep {
		return nil
	}
	var errs []error
	for _, h := range handles {
		if err := set(h, Sleep); err != nil {
			errs = append(errs, fmt.Errorf("sleep device %d on close: %w", h, err))
		}
	}
	return errors.Join(errs...)
}

// sortedHandles returns the connected devices in a stable order, so that
// errors come back in a stable order. The caller holds c.mu.
func (c *Controller) sortedHandles() []uint32 {
	handles := make([]uint32, 0, len(c.handles))
	for h := range c.handles {
		handles = append(handles, h)
	}
	sort.Slice(handles, func(i, j int) bool { return handles[i] < handles[j] })
	return handles
}

func (c *Controller) switchTo(mode Mode) (int, error) {
	c.mu.Lock()
	defer c.mu.Unlock()

	c.asleep = mode == Sleep
	if c.onChange != nil {
		c.onChange(mode)
	}

	handles := c.sortedHandles()
	var errs []error
	for _, h := range handles {
		errs = append(errs, c.send(h, mode))
	}
	return len(handles), errors.Join(errs...)
}

func (c *Controller) mode() Mode {
	if c.asleep {
		return Sleep
	}
	return Normal
}

func (c *Controller) send(handle uint32, mode Mode) error {
	if err := c.set(handle, mode); err != nil {
		return fmt.Errorf("set device %d to %s mode: %w", handle, mode, err)
	}
	return nil
}

// HandleCommand runs a DoCommand request of the form {"command": "sleep"},
// {"command": "wake"} or {"command": "status"}.
func (c *Controller) HandleCommand(cmd map[string]interface{}) (map[string]interface{}, error) {
	raw, ok := cmd["command"]
	if !ok {
		return nil, errors.New(`missing "command": use "sleep", "wake" or "status"`)
	}
	name, ok := raw.(string)
	if !ok {
		return nil, fmt.Errorf(`"command" must be a string, got %T`, raw)
	}

	var err error
	switch name {
	case "sleep":
		_, err = c.Sleep()
	case "wake":
		_, err = c.Wake()
	case "status":
	default:
		return nil, fmt.Errorf(`unknown command %q: use "sleep", "wake" or "status"`, name)
	}
	if err != nil {
		return nil, err
	}

	return map[string]interface{}{
		"asleep":  c.Asleep(),
		"devices": c.Devices(),
	}, nil
}

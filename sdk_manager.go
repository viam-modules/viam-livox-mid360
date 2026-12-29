package main

import (
	"encoding/json"
	"fmt"
	"os"
	"path/filepath"
	"sync"

	"github.com/viamrobotics/livox-mid-360/workmode"
)

type sdkManager struct {
	mu       sync.Mutex
	refCount int
	tmpDir   string

	// power tracks connected devices and whether the user put them to sleep.
	// It has its own lock, so SDK callbacks never wait on mu, which Release
	// holds while it shuts the SDK down.
	power *workmode.Controller
}

var sdkMgr = &sdkManager{
	power: workmode.New(bridgeSetWorkMode, func(workmode.Mode) {
		// points buffered before a sleep or wake are not part of a whole frame
		frames.reset()
	}),
}

func (m *sdkManager) Acquire(cfg *Config) error {
	m.mu.Lock()
	defer m.mu.Unlock()

	m.refCount++
	if m.refCount > 1 {
		return nil
	}

	cfgPath, err := m.generateConfig(cfg)
	if err != nil {
		m.refCount--
		return fmt.Errorf("generate SDK config: %w", err)
	}

	hostIP := cfg.HostIP
	if err := bridgeInit(cfgPath, hostIP); err != nil {
		m.refCount--
		return fmt.Errorf("SDK init: %w", err)
	}

	bridgeRegisterCallbacks()

	if err := bridgeStart(); err != nil {
		bridgeUninit()
		m.refCount--
		return fmt.Errorf("SDK start: %w", err)
	}

	return nil
}

// Release drops one component's hold on the SDK. When the last component
// releases, the SDK shuts down; if sleepOnClose is true, the lidar is put to
// sleep first so it stops spinning and streaming. The setting of the last
// component to close decides.
//
// A component that is rebuilt (on any config change, since they are
// AlwaysRebuild) releases and acquires again. If it was the only one, the
// lidar sleeps and then wakes when the new session finds it, so point clouds
// pause for a few seconds while the motor spins back up.
func (m *sdkManager) Release(sleepOnClose bool) error {
	m.mu.Lock()
	defer m.mu.Unlock()

	m.refCount--
	if m.refCount > 0 {
		return nil
	}
	m.refCount = 0

	// The next SDK session finds the lidar again and wakes it. Sleep must be
	// confirmed before uninit, which drops requests still queued.
	err := m.power.Shutdown(sleepOnClose, bridgeSetWorkModeAndWait)
	bridgeUninit()
	if m.tmpDir != "" {
		os.RemoveAll(m.tmpDir)
		m.tmpDir = ""
	}
	return err
}

func (m *sdkManager) generateConfig(cfg *Config) (string, error) {
	// Match the SDK2 sample mid360_config.json format
	sdkCfg := map[string]interface{}{
		"MID360": map[string]interface{}{
			"lidar_net_info": map[string]interface{}{
				"cmd_data_port":   56100,
				"push_msg_port":   56200,
				"point_data_port": 56300,
				"imu_data_port":   56400,
				"log_data_port":   56500,
			},
			"host_net_info": []map[string]interface{}{
				{
					"host_ip":         cfg.HostIP,
					"cmd_data_port":   56101,
					"push_msg_port":   56201,
					"point_data_port": 56301,
					"imu_data_port":   56401,
					"log_data_port":   56501,
					"lidar_ip":        []string{cfg.SensorIP},
				},
			},
		},
	}

	dir, err := os.MkdirTemp("", "livox-mid360-*")
	if err != nil {
		return "", err
	}
	m.tmpDir = dir

	path := filepath.Join(dir, "config.json")
	data, err := json.MarshalIndent(sdkCfg, "", "  ")
	if err != nil {
		return "", err
	}

	return path, os.WriteFile(path, data, 0644)
}

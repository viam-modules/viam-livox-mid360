package main

/*
#cgo CFLAGS: -I${SRCDIR}/third_party/Livox-SDK2/include
#cgo CXXFLAGS: -I${SRCDIR}/third_party/Livox-SDK2/include -std=c++11
#cgo LDFLAGS: -L${SRCDIR}/third_party/Livox-SDK2/build/sdk_core -llivox_lidar_sdk_static -lstdc++ -lpthread
#include <stdlib.h>
#include <stdbool.h>
#include "cbridge.h"
#include "livox_lidar_def.h"
*/
import "C"
import (
	"encoding/binary"
	"fmt"
	"math"
	"sync"
	"sync/atomic"
	"time"
	"unsafe"

	"github.com/viamrobotics/livox-mid-360/framegate"
	"github.com/viamrobotics/livox-mid-360/workmode"
)

// Point data extracted from SDK callbacks.
type pointData struct {
	X, Y, Z      int32
	Reflectivity uint8
	Tag          uint8
	// nanoseconds after the first point of the frame this point is in
	OffsetNs uint32
}

// IMU reading extracted from SDK callbacks.
type imuReading struct {
	GyroX, GyroY, GyroZ float32
	AccX, AccY, AccZ    float32
	Timestamp           uint64
}

// frameBuffer double-buffers point cloud frames.
type frameBuffer struct {
	mu             sync.Mutex
	writing        []pointData
	reading        []pointData
	frameCnt       uint8
	writeTimestamp uint64
	readTimestamp  uint64
	// tells readers when reading holds a frame they may take
	ready       *framegate.Gate
	initialized bool
}

// reset drops buffered points and any frame not yet read, so that points
// from before a sleep never end up in a frame served after it.
func (f *frameBuffer) reset() {
	f.mu.Lock()
	defer f.mu.Unlock()
	f.writing = f.writing[:0]
	f.reading = f.reading[:0]
	f.initialized = false
	f.ready.Discard()
}

var (
	frames    = &frameBuffer{ready: framegate.New()}
	latestIMU atomic.Value // stores *imuReading
)

//export goPointCloudCallback
func goPointCloudCallback(handle C.uint32_t, devType C.uint8_t, data *C.LivoxLidarEthernetPacket) {
	pkt := unsafe.Pointer(data)
	dotNum := uint16(C.pkt_dot_num(pkt))
	dataType := uint8(C.pkt_data_type(pkt))
	timeInterval := uint64(C.pkt_time_interval(pkt))

	var tsBuf [8]byte
	C.pkt_timestamp(pkt, (*C.uint8_t)(unsafe.Pointer(&tsBuf[0])))
	ts := binary.LittleEndian.Uint64(tsBuf[:])

	// Only handle high-res cartesian for now
	if dataType != C.kLivoxLidarCartesianCoordinateHighData {
		return
	}

	frames.mu.Lock()
	defer frames.mu.Unlock()

	// Time-based framing: accumulate 100ms of data per frame (~10Hz)
	const frameIntervalNs = 100_000_000 // 100ms
	if frames.initialized && ts-frames.writeTimestamp >= frameIntervalNs {
		frames.reading, frames.writing = frames.writing, frames.reading[:0]
		frames.readTimestamp = frames.writeTimestamp
		frames.ready.Publish()
		if feed := lioFeed.Load(); feed != nil {
			feed.pushSweep(frames.readTimestamp, frames.reading)
		}
	}

	frames.initialized = true
	if len(frames.writing) == 0 {
		frames.writeTimestamp = ts
	}

	// The header's timestamp is the time of the packet's first point, and its
	// time interval is how long the whole packet took in units of 0.1 us, with
	// the points evenly spaced over it.
	var pointIntervalNs uint64
	if dotNum > 0 {
		pointIntervalNs = timeInterval * 100 / uint64(dotNum)
	}
	packetOffsetNs := ts - frames.writeTimestamp

	// Copy points from packet
	base := C.pkt_data(pkt)
	pointSize := C.sizeof_LivoxLidarCartesianHighRawPoint
	for i := uint16(0); i < dotNum; i++ {
		p := (*C.LivoxLidarCartesianHighRawPoint)(unsafe.Add(base, uintptr(i)*uintptr(pointSize)))
		frames.writing = append(frames.writing, pointData{
			X:            int32(p.x),
			Y:            int32(p.y),
			Z:            int32(p.z),
			Reflectivity: uint8(p.reflectivity),
			Tag:          uint8(p.tag),
			OffsetNs:     uint32(min(packetOffsetNs+uint64(i)*pointIntervalNs, math.MaxUint32)),
		})
	}
}

//export goImuCallback
func goImuCallback(handle C.uint32_t, devType C.uint8_t, data *C.LivoxLidarEthernetPacket) {
	pkt := unsafe.Pointer(data)
	dataType := uint8(C.pkt_data_type(pkt))
	if dataType != C.kLivoxLidarImuData {
		return
	}

	var tsBuf [8]byte
	C.pkt_timestamp(pkt, (*C.uint8_t)(unsafe.Pointer(&tsBuf[0])))
	ts := binary.LittleEndian.Uint64(tsBuf[:])

	p := (*C.LivoxLidarImuRawPoint)(C.pkt_data(pkt))
	gx, gy, gz := float32(p.gyro_x), float32(p.gyro_y), float32(p.gyro_z)
	ax, ay, az := float32(p.acc_x), float32(p.acc_y), float32(p.acc_z)

	latestIMU.Store(&imuReading{
		GyroX: gx, GyroY: gy, GyroZ: gz,
		AccX: ax, AccY: ay, AccZ: az,
		Timestamp: ts,
	})

	// Feed dead reckoner at 200Hz
	dr.update(gx, gy, gz, ax, ay, az, ts)

	if feed := lioFeed.Load(); feed != nil {
		feed.pushIMU(imuReading{
			GyroX: gx, GyroY: gy, GyroZ: gz,
			AccX: ax, AccY: ay, AccZ: az,
			Timestamp: ts,
		})
	}
}

//export goInfoChangeCallback
func goInfoChangeCallback(handle C.uint32_t, info *C.LivoxLidarInfo) {
	sn := C.GoStringN(&info.sn[0], 16)
	ip := C.GoStringN(&info.lidar_ip[0], 16)

	fmt.Printf("Livox device connected: handle=%d sn=%s ip=%s\n", uint32(handle), sn, ip)

	// Normal work mode, or sleep if the user asked for it before this device
	// connected. A restarted module always starts awake.
	if err := sdkMgr.power.Connected(uint32(handle)); err != nil {
		fmt.Printf("Livox device %d: %v\n", uint32(handle), err)
	}
	C.bridge_enable_imu(handle)
}

// Go wrappers for calling C bridge functions.

func bridgeInit(cfgPath, hostIP string) error {
	cPath := C.CString(cfgPath)
	defer C.free(unsafe.Pointer(cPath))
	cHost := C.CString(hostIP)
	defer C.free(unsafe.Pointer(cHost))

	if C.bridge_init(cPath, cHost) != 0 {
		return fmt.Errorf("LivoxLidarSdkInit failed")
	}
	return nil
}

func bridgeStart() error {
	if C.bridge_start() != 0 {
		return fmt.Errorf("LivoxLidarSdkStart failed")
	}
	return nil
}

func bridgeRegisterCallbacks() {
	C.bridge_register_callbacks()
}

func bridgeUninit() {
	C.bridge_uninit()
}

// bridgeSetWorkMode asks one device to change work mode. A nil error means
// the SDK queued the request; the device applies it a moment later.
func bridgeSetWorkMode(handle uint32, mode workmode.Mode) error {
	cMode, err := cWorkMode(mode)
	if err != nil {
		return err
	}
	if status := C.bridge_set_work_mode(C.uint32_t(handle), cMode); status != 0 {
		return fmt.Errorf("SetLivoxLidarWorkMode failed: livox_status %d", int(status))
	}
	return nil
}

// workModeConfirmTimeout bounds how long closing a component waits for the
// lidar to confirm it is going to sleep.
const workModeConfirmTimeout = time.Second

// bridgeSetWorkModeAndWait is bridgeSetWorkMode, but it returns only once the
// device has confirmed the change, or after workModeConfirmTimeout. Use it
// right before shutting the SDK down, which drops requests still queued.
func bridgeSetWorkModeAndWait(handle uint32, mode workmode.Mode) error {
	cMode, err := cWorkMode(mode)
	if err != nil {
		return err
	}
	rc := int(C.bridge_set_work_mode_wait(C.uint32_t(handle), cMode, C.int(workModeConfirmTimeout.Milliseconds())))
	switch {
	case rc == 0:
		return nil
	case rc == C.BRIDGE_ERR_TIMEOUT:
		return fmt.Errorf("lidar did not confirm %s mode within %v", mode, workModeConfirmTimeout)
	case rc >= C.BRIDGE_ERR_DEVICE_BASE:
		return fmt.Errorf("lidar rejected %s mode: ret_code %d", mode, rc-C.BRIDGE_ERR_DEVICE_BASE)
	default:
		return fmt.Errorf("SetLivoxLidarWorkMode failed: livox_status %d", rc)
	}
}

// cWorkMode maps a mode to the Mid-360's work_tgt_mode value.
//
// The SDK's enum names come from other Livox models. The Mid-360 accepts
// only 0x01 (sampling) and 0x02 (idle: motor and laser off, still on the
// network). It rejects 0x03, the SDK's kLivoxLidarSleep, with ret_code 0x03
// on key 0x001a (work_tgt_mode). So sleep is 0x02, kLivoxLidarWakeUp.
func cWorkMode(mode workmode.Mode) (C.int, error) {
	switch mode {
	case workmode.Normal:
		return C.kLivoxLidarNormal, nil
	case workmode.Sleep:
		return C.kLivoxLidarWakeUp, nil
	default:
		return 0, fmt.Errorf("unknown work mode %v", mode)
	}
}

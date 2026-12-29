package main

import (
	"errors"
)

// errAsleep is returned by reads while the lidar is asleep, so callers see
// why there is no data instead of a timeout or a stale reading.
var errAsleep = errors.New(`lidar is asleep: send DoCommand {"command": "wake"} to resume`)

// doPowerCommand handles DoCommand for both components. They share one
// lidar, so sleeping it through either stops both.
func doPowerCommand(cmd map[string]interface{}) (map[string]interface{}, error) {
	return sdkMgr.power.HandleCommand(cmd)
}

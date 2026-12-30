#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <chrono>
#include <future>
#include <memory>
#include "cbridge.h"
#include "livox_lidar_api.h"
#include "_cgo_export.h"

static void pointCloudCb(const uint32_t handle, const uint8_t dev_type,
                          LivoxLidarEthernetPacket *data, void *client_data) {
    if (data) {
        goPointCloudCallback(handle, dev_type, data);
    }
}

static void imuCb(const uint32_t handle, const uint8_t dev_type,
                   LivoxLidarEthernetPacket *data, void *client_data) {
    if (data) {
        goImuCallback(handle, dev_type, data);
    }
}

static void infoChangeCb(const uint32_t handle, const LivoxLidarInfo *info,
                          void *client_data) {
    if (info) {
        goInfoChangeCallback(handle, (LivoxLidarInfo *)info);
    }
}

int bridge_init(const char *cfg_path, const char *host_ip) {
    return LivoxLidarSdkInit(cfg_path, host_ip, nullptr) ? 0 : -1;
}

int bridge_start(void) {
    return LivoxLidarSdkStart() ? 0 : -1;
}

void bridge_register_callbacks(void) {
    SetLivoxLidarPointCloudCallBack(pointCloudCb, nullptr);
    SetLivoxLidarImuDataCallback(imuCb, nullptr);
    SetLivoxLidarInfoChangeCallback(infoChangeCb, nullptr);
}

void bridge_uninit(void) {
    LivoxLidarSdkUninit();
}

// Reports a work mode request the device rejected. Without it a rejection
// is silent: the SDK only logs that an ack arrived.
static void workModeResultCb(livox_status status, uint32_t handle,
                             LivoxLidarAsyncControlResponse *response, void *client_data) {
    int mode = (int)(intptr_t)client_data;
    if (status != kLivoxLidarStatusSuccess) {
        fprintf(stderr, "Livox device %u: set work mode 0x%02x failed: livox_status %d\n",
                handle, mode, (int)status);
    } else if (response && response->ret_code != 0) {
        fprintf(stderr, "Livox device %u: rejected work mode 0x%02x: ret_code 0x%02x, error_key 0x%04x\n",
                handle, mode, response->ret_code, response->error_key);
    }
}

int bridge_set_work_mode(uint32_t handle, int mode) {
    return SetLivoxLidarWorkMode(handle, (LivoxLidarWorkMode)mode, workModeResultCb,
                                 (void *)(intptr_t)mode);
}

// State shared between bridge_set_work_mode_wait and the SDK's reply. The
// reply can arrive after the wait gives up, so it holds its own reference.
struct WorkModeWait {
    std::promise<int> done;
};

static void workModeAckCb(livox_status status, uint32_t handle,
                          LivoxLidarAsyncControlResponse *response, void *client_data) {
    auto *holder = static_cast<std::shared_ptr<WorkModeWait> *>(client_data);
    int rc = 0;
    if (status != kLivoxLidarStatusSuccess) {
        rc = (int)status;
    } else if (response && response->ret_code != 0) {
        rc = BRIDGE_ERR_DEVICE_BASE + response->ret_code;
    }
    (*holder)->done.set_value(rc);
    delete holder;
}

int bridge_set_work_mode_wait(uint32_t handle, int mode, int timeout_ms) {
    auto state = std::make_shared<WorkModeWait>();
    std::future<int> reply = state->done.get_future();
    // freed by workModeAckCb; leaked if the SDK shuts down without replying
    auto *holder = new std::shared_ptr<WorkModeWait>(state);

    livox_status status = SetLivoxLidarWorkMode(handle, (LivoxLidarWorkMode)mode,
                                                workModeAckCb, holder);
    if (status != kLivoxLidarStatusSuccess) {
        delete holder;
        return (int)status;
    }
    if (reply.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready) {
        return BRIDGE_ERR_TIMEOUT;
    }
    return reply.get();
}

int bridge_enable_imu(uint32_t handle) {
    return EnableLivoxLidarImuData(handle, nullptr, nullptr);
}

uint8_t pkt_frame_cnt(void *pkt) {
    return ((LivoxLidarEthernetPacket *)pkt)->frame_cnt;
}

uint16_t pkt_dot_num(void *pkt) {
    return ((LivoxLidarEthernetPacket *)pkt)->dot_num;
}

uint16_t pkt_time_interval(void *pkt) {
    return ((LivoxLidarEthernetPacket *)pkt)->time_interval;
}

uint8_t pkt_data_type(void *pkt) {
    return ((LivoxLidarEthernetPacket *)pkt)->data_type;
}

uint8_t pkt_time_type(void *pkt) {
    return ((LivoxLidarEthernetPacket *)pkt)->time_type;
}

void pkt_timestamp(void *pkt, uint8_t *out) {
    memcpy(out, ((LivoxLidarEthernetPacket *)pkt)->timestamp, 8);
}

void *pkt_data(void *pkt) {
    return ((LivoxLidarEthernetPacket *)pkt)->data;
}

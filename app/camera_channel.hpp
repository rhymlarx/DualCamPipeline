#pragma once

#include <cstdint>
#include <mutex>

#include "frame_ref.hpp"

#include "mpi_vicap_api.h"

// CSI 是物理摄像头接口；DEV 是 VICAP 采集设备。
// 二者分别配置，不能混为一个编号。
struct CameraConfig {
    const char* name = "L";

    k_u32 csi_index = 0;
    k_vicap_dev dev_id = VICAP_DEV_ID_0;

    // Single-camera capture defaults to ONLINE. Dual-camera capture selects OFFLINE.
    k_vicap_work_mode work_mode = VICAP_WORK_ONLINE_MODE;

    // 传感器探测使用 1080p@30。
    k_u32 sensor_width = 1920;
    k_u32 sensor_height = 1080;
    k_u32 sensor_fps = 30;

    // CHN0 输出尺寸，可以与传感器模式不同。
    k_u32 output_width = 1920;
    k_u32 output_height = 1080;

    k_u32 buffer_num = 6;

    k_bool ae_enable = K_TRUE;
    k_bool awb_enable = K_TRUE;
    k_bool dnr3_enable = K_TRUE;

    k_vicap_mirror mirror = VICAP_MIRROR_NONE;
    k_u32 output_buffer_num = 0; // 0 reuses buffer_num for the output pool.
};

struct CameraStats {
    std::uint64_t get_attempts = 0;
    std::uint64_t acquired = 0;
    std::uint64_t released = 0;
    std::uint64_t get_failed = 0;
    std::uint64_t release_failed = 0;
    std::uint64_t peak_held = 0;
    std::uint64_t duplicate_releases = 0;

    std::uint64_t outstanding() const
    {
        return acquired - released;
    }
};

// CHN0 only. One producer may dump frames while downstream tasks return leases.
// Lifecycle operations run with workers stopped. Use one get_frame overload per run.
class CameraChannel {
public:
    CameraChannel() = default;

    CameraChannel(const CameraChannel&) = delete;
    CameraChannel& operator=(const CameraChannel&) = delete;
    CameraChannel(CameraChannel&&) = delete;
    CameraChannel& operator=(CameraChannel&&) = delete;

    int init(const CameraConfig& config);
    int start();

    // 输出的是帧描述符，不复制图像像素。
    // 调用者只能借用其中地址，release_frame 后不可再访问。
    int get_frame(k_video_frame_info& frame, k_u32 timeout_ms);

    // Transfers a successful dump to an empty, movable owner.
    int get_frame(FrameRef& frame, k_u32 timeout_ms);

    // 归还内部保存的原始描述符，避免调用者传错帧。
    int release_frame();

    int stop();
    int deinit();

    // 正常顺序：归还当前帧 -> stop -> deinit。
    int close();

    CameraStats stats() const;

private:
    friend class FrameRef;

    int dump_frame(k_video_frame_info& frame, k_u32 timeout_ms);
    int return_frame(const k_video_frame_info& frame);
    void count_duplicate_release();
    int log_error(const char* operation, int ret) const;

    CameraConfig config_{};
    mutable std::mutex stats_mutex_;
    CameraStats stats_{};

    k_vicap_sensor_info sensor_info_{};
    k_video_frame_info held_frame_{};

    bool initialized_ = false;
    bool needs_deinit_ = false;

    bool started_ = false;
    bool stream_attempted_ = false;

    bool frame_held_ = false;

};

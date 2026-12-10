/*
 * Portions adapted from sample_vicap_sensor.c.
 *
 * Copyright (c) 2025, Canaan Bright Sight Co., Ltd
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright
 * notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 * notice, this list of conditions and the following disclaimer in the
 * documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND
 * CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "camera_channel.hpp"

#include <cstdio>

#include "k_vb_comm.h"
#include "mpi_sensor_api.h"

namespace {

// 应用自身的错误码，与 SDK 原始返回码区分。
constexpr int APP_BAD_STATE = -10001;
constexpr int APP_BAD_CONFIG = -10002;
constexpr int APP_RELEASE_UNCERTAIN = -10003;

} // namespace

int CameraChannel::log_error(const char* operation, int ret) const
{
    std::printf(
        "DUALCAM_CAMERA_ERROR cam=%s op=%s dev=%d chn=0 ret=0x%08x\n",
        config_.name,
        operation,
        static_cast<int>(config_.dev_id),
        static_cast<unsigned int>(ret));

    return ret;
}

int CameraChannel::init(const CameraConfig& config)
{
    if (needs_deinit_ || stream_attempted_ || stats_.outstanding()) {
        return log_error("init_state", APP_BAD_STATE);
    }

    // 保留 GC2093 的 1080p 输入约束；每个实例配置一个采集设备。
    if (config.name == nullptr ||
        config.csi_index > 2 ||
        (config.work_mode != VICAP_WORK_ONLINE_MODE &&
         config.work_mode != VICAP_WORK_OFFLINE_MODE) ||
        static_cast<unsigned int>(config.dev_id) > 2 ||
        config.sensor_width != 1920 ||
        config.sensor_height != 1080 ||
        config.sensor_fps != 30 ||
        config.output_width == 0 ||
        config.output_height == 0 ||
        config.output_width > config.sensor_width ||
        config.output_height > config.sensor_height ||
        config.output_width % 8 != 0 ||
        config.output_height % 2 != 0 ||
        config.buffer_num < 3 ||
        config.buffer_num > 16 ||
        (config.output_buffer_num != 0 &&
         (config.output_buffer_num < 3 || config.output_buffer_num > 16))) {
        return log_error("config", APP_BAD_CONFIG);
    }

    config_ = config;
    stats_ = {};
    sensor_info_ = {};
    held_frame_ = {};

    // 第一步：在指定 CSI 上探测传感器模式。
    k_vicap_probe_config probe{};
    probe.csi_num = config_.csi_index;
    probe.width = config_.sensor_width;
    probe.height = config_.sensor_height;
    probe.fps = config_.sensor_fps;

    int ret = kd_mpi_sensor_adapt_get(&probe, &sensor_info_);
    if (ret != 0) {
        return log_error("sensor_adapt_get", ret);
    }

    ret = kd_mpi_vicap_get_sensor_info(
        sensor_info_.sensor_type, &sensor_info_);

    if (ret != 0) {
        return log_error("get_sensor_info", ret);
    }

    if (sensor_info_.sensor_name == nullptr ||
        sensor_info_.width != config_.sensor_width ||
        sensor_info_.height != config_.sensor_height) {
        return log_error("sensor_mode", APP_BAD_CONFIG);
    }

    std::printf(
        "DUALCAM_CAMERA_SENSOR cam=%s csi_request=%u csi_info=%d "
        "dev=%d name=%s sensor=%ux%u fps_raw=%u\n",
        config_.name,
        config_.csi_index,
        static_cast<int>(sensor_info_.csi_num),
        static_cast<int>(config_.dev_id),
        sensor_info_.sensor_name,
        static_cast<unsigned int>(sensor_info_.width),
        static_cast<unsigned int>(sensor_info_.height),
        static_cast<unsigned int>(sensor_info_.fps));

    // 第二步：配置 VICAP 设备。
    k_vicap_dev_attr dev{};
    dev.acq_win.width = sensor_info_.width;
    dev.acq_win.height = sensor_info_.height;

    // Work mode is selected by the caller; input is a physical sensor.
    dev.mode = config_.work_mode;
    dev.input_type = VICAP_INPUT_TYPE_SENSOR;
    dev.buffer_num = config_.buffer_num;
    dev.buffer_size = VB_ALIGN_UP(
        config_.sensor_width * config_.sensor_height * 2, 4096);
    dev.buffer_pool_id = VB_INVALID_POOLID;
    dev.sensor_info = sensor_info_;

    dev.pipe_ctrl.data = 0xFFFFFFFF;
    dev.pipe_ctrl.bits.ae_enable = config_.ae_enable;
    dev.pipe_ctrl.bits.awb_enable = config_.awb_enable;
    dev.pipe_ctrl.bits.ahdr_enable = K_FALSE;
    dev.pipe_ctrl.bits.dnr3_enable = config_.dnr3_enable;

    dev.dw_enable = K_FALSE;
    dev.mirror = config_.mirror;

    ret = kd_mpi_vicap_set_dev_attr(config_.dev_id, dev);
    if (ret != 0) {
        return log_error("set_dev_attr", ret);
    }

    // 第三步：只配置 CHN0，输出到内存供应用取帧。
    k_vicap_chn_attr channel{};
    channel.out_win.width = config_.output_width;
    channel.out_win.height = config_.output_height;

    channel.crop_win = dev.acq_win;
    channel.scale_win = channel.out_win;

    const bool needs_scale =
        config_.output_width != sensor_info_.width ||
        config_.output_height != sensor_info_.height;

    // 缩放时沿用原示例 CHN1 的全幅 crop + scale 配置方式。
    channel.crop_enable = needs_scale ? K_TRUE : K_FALSE;
    channel.scale_enable = needs_scale ? K_TRUE : K_FALSE;

    channel.chn_enable = K_TRUE;
    channel.pix_format = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    channel.buffer_num = config_.output_buffer_num ? config_.output_buffer_num : config_.buffer_num;
    channel.buffer_size = VB_ALIGN_UP(
        config_.output_width * config_.output_height * 3 / 2, 4096);
    channel.buffer_pool_id = VB_INVALID_POOLID;
    channel.alignment = 12;
    channel.fps = 0; // 保持源帧率。

    ret = kd_mpi_vicap_set_chn_attr(
        config_.dev_id, VICAP_CHN_ID_0, channel);

    if (ret != 0) {
        return log_error("set_chn_attr", ret);
    }

    // init 可能在失败前已经创建了部分资源。
    // 标记需要清理，由 main 的统一退出路径调用 close()。
    needs_deinit_ = true;

    ret = kd_mpi_vicap_init(config_.dev_id);
    if (ret != 0) {
        return log_error("vicap_init", ret);
    }

    initialized_ = true;

    std::printf(
        "DUALCAM_CAMERA_INIT cam=%s output=%ux%u buffers=%u ret=0\n",
        config_.name,
        config_.output_width,
        config_.output_height,
        config_.buffer_num);

    return 0;
}

int CameraChannel::start()
{
    if (!initialized_ || started_ ||
        stream_attempted_ || stats_.release_failed) {
        return log_error("start_state", APP_BAD_STATE);
    }

    // 即使 start 失败，也让 close 尝试 stop，
    // 处理启动过程中可能形成的部分状态。
    stream_attempted_ = true;

    const int ret = kd_mpi_vicap_start_stream(config_.dev_id);
    if (ret != 0) {
        return log_error("start_stream", ret);
    }

    started_ = true;
    std::printf("DUALCAM_CAMERA_START cam=%s ret=0\n", config_.name);
    return 0;
}

int CameraChannel::get_frame(
    k_video_frame_info& frame, k_u32 timeout_ms)
{
    if (stats().outstanding()) {
        return log_error("get_state", APP_BAD_STATE);
    }

    held_frame_ = {};
    const int ret = dump_frame(held_frame_, timeout_ms);
    if (ret == 0) {
        frame_held_ = true;
        frame = held_frame_;
    }
    return ret;
}

int CameraChannel::get_frame(FrameRef& frame, k_u32 timeout_ms)
{
    if (frame_held_ || frame) {
        return log_error("get_lease_state", APP_BAD_STATE);
    }

    k_video_frame_info descriptor{};
    const int ret = dump_frame(descriptor, timeout_ms);
    if (ret == 0) {
        frame = FrameRef(*this, descriptor);
    }
    return ret;
}

int CameraChannel::dump_frame(k_video_frame_info& frame, k_u32 timeout_ms)
{
    if (!started_ || timeout_ms == 0) {
        return log_error("get_state", APP_BAD_STATE);
    }

    {
        std::lock_guard<std::mutex> lock(stats_mutex_);
        if (stats_.release_failed) return APP_RELEASE_UNCERTAIN;
        ++stats_.get_attempts;
    }

    // A blocking dump must allow another task to return an earlier frame.
    const int ret = kd_mpi_vicap_dump_frame(
        config_.dev_id, VICAP_CHN_ID_0, VICAP_DUMP_YUV, &frame, timeout_ms);

    std::lock_guard<std::mutex> lock(stats_mutex_);
    if (ret == 0) {
        ++stats_.acquired;
        const auto held = stats_.outstanding();
        if (held > stats_.peak_held) stats_.peak_held = held;
    } else {
        ++stats_.get_failed;
    }
    return ret;
}

int CameraChannel::return_frame(const k_video_frame_info& frame)
{
    std::lock_guard<std::mutex> lock(stats_mutex_);
    const int ret = kd_mpi_vicap_dump_release(config_.dev_id, VICAP_CHN_ID_0, &frame);
    if (ret == 0) {
        ++stats_.released;
        return 0;
    }

    // The SDK does not specify retry semantics. Keep this lease outstanding
    // and allow other leases to return once, without retrying the failed one.
    ++stats_.release_failed;
    return log_error("dump_release", ret);
}

int CameraChannel::release_frame()
{
    if (stats().release_failed) return APP_RELEASE_UNCERTAIN;
    if (!frame_held_) return 0;

    const int ret = return_frame(held_frame_);
    if (ret == 0) {
        frame_held_ = false;
        held_frame_ = {};
    }
    return ret;
}

CameraStats CameraChannel::stats() const
{
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
}

void CameraChannel::count_duplicate_release()
{
    std::lock_guard<std::mutex> lock(stats_mutex_);
    ++stats_.duplicate_releases;
}

int FrameRef::reset() noexcept
{
    if (!std::exchange(active_, false)) return 0;
    return camera_->return_frame(frame_);
}

int FrameRef::release() noexcept
{
    if (!active_ && camera_) camera_->count_duplicate_release();
    return reset();
}

int CameraChannel::stop()
{
    if (stats_.outstanding()) {
        return log_error("stop_with_frame", APP_BAD_STATE);
    }

    if (!stream_attempted_) {
        return 0;
    }

    const int ret = kd_mpi_vicap_stop_stream(config_.dev_id);
    if (ret != 0) {
        return log_error("stop_stream", ret);
    }

    started_ = false;
    stream_attempted_ = false;

    std::printf("DUALCAM_CAMERA_STOP cam=%s ret=0\n", config_.name);
    return 0;
}

int CameraChannel::deinit()
{
    if (stream_attempted_ || stats_.outstanding()) {
        return log_error("deinit_state", APP_BAD_STATE);
    }

    if (!needs_deinit_) {
        return 0;
    }

    const int ret = kd_mpi_vicap_deinit(config_.dev_id);
    if (ret != 0) {
        return log_error("vicap_deinit", ret);
    }

    initialized_ = false;
    needs_deinit_ = false;

    std::printf("DUALCAM_CAMERA_DEINIT cam=%s ret=0\n", config_.name);
    return 0;
}

int CameraChannel::close()
{
    int ret = release_frame();
    if (ret != 0) {
        return ret;
    }

    ret = stop();
    if (ret != 0) {
        return ret;
    }

    return deinit();
}
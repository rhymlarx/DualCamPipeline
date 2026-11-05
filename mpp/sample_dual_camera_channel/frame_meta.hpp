#pragma once

#include <cstdint>
#include "k_video_comm.h"

enum class CameraId : std::uint8_t { Left = 0, Right = 1 };

// Identity is (round, camera_id, seq) within one application run.
// Metadata owns no pixels; releasing the frame remains CameraChannel's job.
struct FrameMeta {
    CameraId camera_id{};
    std::uint32_t round = 0;
    std::uint32_t csi_index = 0;
    std::uint32_t dev_id = 0;
    std::uint32_t chn_id = 0;
    std::uint64_t seq = 0;        // Successful application gets, not sensor frames.
    std::uint64_t arrival_us = 0; // CLOCK_MONOTONIC immediately after get_frame.
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    k_pixel_format pixel_format{};
    std::uint32_t stride[3]{};
    std::uint32_t pool_id = 0;
};

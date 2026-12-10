#pragma once

#include <utility>

#include "k_video_comm.h"

class CameraChannel;

// A lease on one VICAP frame. The originating CameraChannel must outlive it.
class FrameRef {
public:
    FrameRef() = default;
    ~FrameRef() { reset(); }

    FrameRef(const FrameRef&) = delete;
    FrameRef& operator=(const FrameRef&) = delete;

    FrameRef(FrameRef&& other) noexcept
        : frame_(other.frame_), camera_(std::exchange(other.camera_, nullptr)),
          active_(std::exchange(other.active_, false))
    {}

    FrameRef& operator=(FrameRef&& other) noexcept
    {
        if (this != &other) {
            reset();
            frame_ = other.frame_;
            camera_ = std::exchange(other.camera_, nullptr);
            active_ = std::exchange(other.active_, false);
        }
        return *this;
    }

    explicit operator bool() const noexcept { return active_; }

    // Valid only while this lease is active.
    const k_video_frame_info& frame() const noexcept { return frame_; }

    // Repeated calls never issue another SDK release.
    int release() noexcept;

private:
    friend class CameraChannel;

    FrameRef(CameraChannel& camera, const k_video_frame_info& frame) noexcept
        : frame_(frame), camera_(&camera), active_(true)
    {}

    int reset() noexcept;

    k_video_frame_info frame_{};
    CameraChannel* camera_ = nullptr;
    bool active_ = false;
};

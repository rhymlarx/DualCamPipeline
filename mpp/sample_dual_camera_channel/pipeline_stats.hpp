#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include "bounded_queue.hpp"
#include "camera_channel.hpp"
#include "stereo_frame_coordinator.hpp"

// All durations are in microseconds on the application's monotonic clock.
enum class PipelineStage : std::size_t {
    GetLeft, GetRight, EnqueueLeft, EnqueueRight,
    PairDelta, PairWait, OutputWait, Age, Count
};

// Fixed storage. Bounds 0..33 ms use 1 ms steps, followed by wider tail buckets.
// The last bucket holds everything above 1 second.
struct LatencyStats {
    static constexpr std::array<std::uint64_t, 39> upper_us{
        0, 1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000,
        10000, 11000, 12000, 13000, 14000, 15000, 16000, 17000,
        18000, 19000, 20000, 21000, 22000, 23000, 24000, 25000,
        26000, 27000, 28000, 29000, 30000, 31000, 32000, 33000,
        50000, 100000, 200000, 500000, 1000000
    };
    std::array<std::uint64_t, upper_us.size() + 1> buckets{};
    std::uint64_t count = 0;
    std::uint64_t sum_us = 0;
    std::uint64_t max_us = 0;

    void add(std::uint64_t duration_us);
    double average_us() const;
    // Upper bound, not an interpolated sample. -1 means no samples.
    std::int64_t percentile_upper_us(unsigned percent) const;
};

struct PipelineSnapshot {
    CameraStats cameras[2]{};
    BoundedQueueStats inputs[2]{};
    BoundedQueueStats output{};
    StereoCoordinatorStats pairing{};
    std::uint64_t consumed = 0;
    std::uint64_t capture_elapsed_us[2]{};
    std::array<LatencyStats, static_cast<std::size_t>(PipelineStage::Count)> latency{};

    const LatencyStats& stage(PipelineStage value) const
    {
        return latency[static_cast<std::size_t>(value)];
    }
};

// One instance per round. No pixels, leases, heap allocation or printing under lock.
// Source camera/queue counters remain owned by those modules.
class PipelineStats {
public:
    void record(PipelineStage stage, std::uint64_t duration_us);
    void update_pairing(const StereoCoordinatorStats& stats);
    void complete_consume();
    void finish_capture(std::size_t side, std::uint64_t elapsed_us);
    PipelineSnapshot snapshot() const;

    static void print_summary(int round, bool final, double elapsed_s,
                              const double (&fps)[2], const PipelineSnapshot& stats);
    static void print_latency(int round, const PipelineSnapshot& stats);

private:
    mutable std::mutex mutex_;
    StereoCoordinatorStats pairing_{};
    std::uint64_t consumed_ = 0;
    std::uint64_t capture_elapsed_us_[2]{};
    std::array<LatencyStats, static_cast<std::size_t>(PipelineStage::Count)> latency_{};
};

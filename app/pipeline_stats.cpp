#include "pipeline_stats.hpp"

#include <algorithm>
#include <cstdio>

#include "canmv_misc.h"

namespace {
unsigned long long number(std::uint64_t value)
{
    return static_cast<unsigned long long>(value);
}
// Use the SDK ioctl and struct directly so missing driver support stays quiet.
bool read_page_memory(canmv_misc_dev_meminfo_t& info)
{
    const int fd = open("/dev/canmv_misc", O_RDONLY);
    if (fd < 0) return false;

    const int ret = ioctl(fd, MISC_DEV_CMD_READ_PAGE, &info);
    close(fd);
    return ret == 0 && info.total_size > 0 && info.free_size <= info.total_size &&
        info.used_size == info.total_size - info.free_size;
}

} // namespace

void LatencyStats::add(std::uint64_t duration_us)
{
    const auto bucket = std::lower_bound(upper_us.begin(), upper_us.end(), duration_us);
    ++buckets[static_cast<std::size_t>(bucket - upper_us.begin())];
    ++count;
    sum_us += duration_us;
    max_us = std::max(max_us, duration_us);
}

double LatencyStats::average_us() const
{
    return count ? sum_us / static_cast<double>(count) : -1.0;
}

std::int64_t LatencyStats::percentile_upper_us(unsigned percent) const
{
    if (!count || percent < 1 || percent > 100) return -1;
    const auto rank = (count * percent + 99) / 100;
    std::uint64_t total = 0;
    for (std::size_t i = 0; i < buckets.size(); ++i) {
        total += buckets[i];
        if (total >= rank) {
            // The observed maximum is a finite upper bound for the overflow bucket.
            return static_cast<std::int64_t>(i < upper_us.size() ? upper_us[i] : max_us);
        }
    }
    return -1;
}

void PipelineStats::record(PipelineStage stage, std::uint64_t duration_us)
{
    std::lock_guard<std::mutex> lock(mutex_);
    latency_[static_cast<std::size_t>(stage)].add(duration_us);
}

void PipelineStats::update_pairing(const StereoCoordinatorStats& stats)
{
    std::lock_guard<std::mutex> lock(mutex_);
    pairing_ = stats;
}

void PipelineStats::complete_consume()
{
    std::lock_guard<std::mutex> lock(mutex_);
    ++consumed_;
}

void PipelineStats::finish_capture(std::size_t side, std::uint64_t elapsed_us)
{
    std::lock_guard<std::mutex> lock(mutex_);
    capture_elapsed_us_[side] = elapsed_us;
}

PipelineSnapshot PipelineStats::snapshot() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    PipelineSnapshot value{};
    value.pairing = pairing_;
    value.consumed = consumed_;
    value.capture_elapsed_us[0] = capture_elapsed_us_[0];
    value.capture_elapsed_us[1] = capture_elapsed_us_[1];
    value.latency = latency_;
    return value;
}

void PipelineStats::print_summary(int round, bool final, double elapsed_s,
                                 const double (&fps)[2], const PipelineSnapshot& s)
{
    // This runs only for a periodic or final summary, after snapshot locks are released.
    canmv_misc_dev_meminfo_t page_memory{};
    const bool page_mem_ok = read_page_memory(page_memory);
    const auto acquired = std::max(s.cameras[0].acquired, s.cameras[1].acquired);
    const double rate = acquired ? s.pairing.paired * 100.0 / acquired : 0.0;
    std::printf("DUALCAM_%s round=%d elapsed_s=%.3f fps_l=%.2f fps_r=%.2f "
                "capture_s_l=%.3f capture_s_r=%.3f acquired_l=%llu acquired_r=%llu released_l=%llu released_r=%llu "
                "get_failed_l=%llu get_failed_r=%llu release_failed_l=%llu release_failed_r=%llu "
                "pairs=%llu pair_rate_pct=%.2f pair_drop_l=%llu pair_drop_r=%llu pair_timeout=%llu "
                "input_drop_l=%llu input_drop_r=%llu produced=%llu consumed=%llu dropped_out=%llu "
                "depth_l=%zu depth_r=%zu depth_out=%zu peak_l=%zu peak_r=%zu peak_out=%zu "
                "active_l=%llu active_r=%llu peak_held_l=%llu peak_held_r=%llu "
                "delta_p95_upper_us=%lld age_p95_upper_us=%lld "
                "page_mem_ok=%d page_total_bytes=%lld page_used_bytes=%lld page_free_bytes=%lld\n",
                final ? "SUMMARY" : "MONITOR", round, elapsed_s, fps[0], fps[1],
                final ? s.capture_elapsed_us[0] / 1000000.0 : elapsed_s,
                final ? s.capture_elapsed_us[1] / 1000000.0 : elapsed_s,
                number(s.cameras[0].acquired), number(s.cameras[1].acquired),
                number(s.cameras[0].released), number(s.cameras[1].released),
                number(s.cameras[0].get_failed), number(s.cameras[1].get_failed),
                number(s.cameras[0].release_failed), number(s.cameras[1].release_failed),
                number(s.pairing.paired), rate, number(s.pairing.left_dropped),
                number(s.pairing.right_dropped), number(s.pairing.timed_out),
                number(s.inputs[0].push_timeouts), number(s.inputs[1].push_timeouts),
                number(s.output.pushed), number(s.consumed), number(s.output.dropped_oldest),
                s.inputs[0].depth, s.inputs[1].depth, s.output.depth,
                s.inputs[0].peak, s.inputs[1].peak, s.output.peak,
                number(s.cameras[0].outstanding()), number(s.cameras[1].outstanding()),
                number(s.cameras[0].peak_held), number(s.cameras[1].peak_held),
                static_cast<long long>(s.stage(PipelineStage::PairDelta).percentile_upper_us(95)),
                static_cast<long long>(s.stage(PipelineStage::Age).percentile_upper_us(95)),
                page_mem_ok,
                page_mem_ok ? static_cast<long long>(page_memory.total_size) : -1,
                page_mem_ok ? static_cast<long long>(page_memory.used_size) : -1,
                page_mem_ok ? static_cast<long long>(page_memory.free_size) : -1);
}

void PipelineStats::print_latency(int round, const PipelineSnapshot& s)
{
    constexpr const char* names[]{
        "get_l", "get_r", "arrival_to_push_return_l", "arrival_to_push_return_r",
        "pair_delta", "arrival_to_pair", "pair_to_consume", "arrival_to_consume"
    };
    static_assert(sizeof(names) / sizeof(names[0]) ==
                  static_cast<std::size_t>(PipelineStage::Count));
    for (std::size_t i = 0; i < s.latency.size(); ++i) {
        const auto& time = s.latency[i];
        std::printf("DUALCAM_LATENCY round=%d stage=%s count=%llu sum_us=%llu avg_us=%.2f "
                    "p50_upper_us=%lld p95_upper_us=%lld p99_upper_us=%lld max_us=%llu "
                    "over_1s=%llu\n", round, names[i], number(time.count), number(time.sum_us),
                    time.average_us(), static_cast<long long>(time.percentile_upper_us(50)),
                    static_cast<long long>(time.percentile_upper_us(95)),
                    static_cast<long long>(time.percentile_upper_us(99)), number(time.max_us),
                    number(time.buckets.back()));
        // Final-only bucket counts allow percentiles to be checked off-board.
        std::printf("DUALCAM_HIST round=%d stage=%s buckets=", round, names[i]);
        for (std::size_t bucket = 0; bucket < time.buckets.size(); ++bucket) {
            std::printf("%s%llu", bucket ? "," : "", number(time.buckets[bucket]));
        }
        std::printf("\n");
    }
}

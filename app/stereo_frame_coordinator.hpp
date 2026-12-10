#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

enum class StereoSide { Left, Right };

template <typename Frame>
struct StereoPair {
    Frame left;
    Frame right;
    std::uint64_t left_us;
    std::uint64_t right_us;
    std::uint64_t delta_us;
    std::uint64_t paired_us = 0; // Monotonic time supplied to submit().
};

struct StereoCoordinatorStats {
    std::uint64_t paired = 0;
    std::uint64_t left_dropped = 0;
    std::uint64_t right_dropped = 0;
    std::uint64_t timed_out = 0; // Also included in the per-side drop counts.
    std::uint64_t max_wait_us = 0; // Arrival to pairing or discard.
};

// Use from one task. Frame can be a move-only owner such as FrameRef.
// Arrival timestamps and nondecreasing now_us values use the same monotonic clock.
// Each submitted arrival_us is at or before its now_us.
template <typename Frame>
class StereoFrameCoordinator {
public:
    static constexpr std::size_t capacity = 4;

    StereoFrameCoordinator(std::uint64_t threshold_us, std::uint64_t timeout_us)
        : threshold_us_(threshold_us), timeout_us_(timeout_us)
    {}

    StereoFrameCoordinator(const StereoFrameCoordinator&) = delete;
    StereoFrameCoordinator& operator=(const StereoFrameCoordinator&) = delete;

    // Takes ownership on every path. A returned pair owns both frames.
    // After close, submitted frames are released without updating stats.
    std::optional<StereoPair<Frame>> submit(
        StereoSide side, std::uint64_t arrival_us, Frame frame, std::uint64_t now_us)
    {
        if (closed_) {
            return std::nullopt;
        }

        expire(now_us);
        auto& latest = latest_arrival_[side_index(side)];
        if (latest && arrival_us < *latest) {
            record_drop(side, arrival_us, now_us);
            return std::nullopt;
        }
        latest = arrival_us;

        if (age_us(arrival_us, now_us) >= timeout_us_) {
            record_drop(side, arrival_us, now_us);
            ++stats_.timed_out;
            return std::nullopt;
        }

        while (size_ != 0 && pending_side_ != side) {
            const auto head_us = pending_at(0).arrival_us;
            if (difference_us(head_us, arrival_us) <= threshold_us_) {
                // Discard skipped frames to keep pair output ordered on both sides.
                const auto nearest = nearest_offset(arrival_us);
                for (std::size_t i = 0; i < nearest; ++i) {
                    drop_head(now_us);
                }

                auto& head = pending_at(0);
                const auto delta = difference_us(head.arrival_us, arrival_us);
                record_wait(head.arrival_us, now_us);
                record_wait(arrival_us, now_us);
                auto pair = side == StereoSide::Left
                    ? StereoPair<Frame>{std::move(frame), std::move(head.frame),
                                        arrival_us, head.arrival_us, delta, now_us}
                    : StereoPair<Frame>{std::move(head.frame), std::move(frame),
                                        head.arrival_us, arrival_us, delta, now_us};
                pop_head();
                ++stats_.paired;
                return pair;
            }

            if (arrival_us < head_us) {
                record_drop(side, arrival_us, now_us);
                return std::nullopt;
            }
            drop_head(now_us);
        }

        if (size_ == capacity) {
            drop_head(now_us);
        }
        pending_[(head_ + size_) % capacity].emplace(Pending{std::move(frame), arrival_us});
        pending_side_ = side;
        ++size_;
        return std::nullopt;
    }

    // Call on a timer or input-queue wait timeout, even when neither camera submits.
    void expire(std::uint64_t now_us)
    {
        while (size_ != 0 && age_us(pending_at(0).arrival_us, now_us) >= timeout_us_) {
            drop_head(now_us);
            ++stats_.timed_out;
        }
    }

    // Releases all pending frames. Already returned pairs belong to the caller.
    void close(std::uint64_t now_us)
    {
        closed_ = true;
        while (size_ != 0) {
            drop_head(now_us);
        }
    }

    StereoCoordinatorStats stats() const { return stats_; }

private:
    struct Pending {
        Frame frame;
        std::uint64_t arrival_us;
    };

    static std::size_t side_index(StereoSide side)
    {
        return side == StereoSide::Left ? 0 : 1;
    }

    static std::uint64_t difference_us(std::uint64_t a, std::uint64_t b)
    {
        return a >= b ? a - b : b - a;
    }

    static std::uint64_t age_us(std::uint64_t arrival_us, std::uint64_t now_us)
    {
        return now_us >= arrival_us ? now_us - arrival_us : 0;
    }

    Pending& pending_at(std::size_t offset)
    {
        return *pending_[(head_ + offset) % capacity];
    }

    std::size_t nearest_offset(std::uint64_t arrival_us)
    {
        std::size_t nearest = 0;
        auto best_delta = difference_us(pending_at(0).arrival_us, arrival_us);
        // A strict improvement keeps the earlier frame when distances tie.
        for (std::size_t i = 1; i < size_; ++i) {
            const auto delta = difference_us(pending_at(i).arrival_us, arrival_us);
            if (delta < best_delta) {
                nearest = i;
                best_delta = delta;
            }
        }
        return nearest;
    }

    void pop_head()
    {
        pending_[head_].reset();
        head_ = (head_ + 1) % capacity;
        --size_;
    }

    void record_wait(std::uint64_t arrival_us, std::uint64_t now_us)
    {
        stats_.max_wait_us = std::max(stats_.max_wait_us, age_us(arrival_us, now_us));
    }

    void record_drop(StereoSide side, std::uint64_t arrival_us, std::uint64_t now_us)
    {
        auto& dropped = side == StereoSide::Left ? stats_.left_dropped : stats_.right_dropped;
        ++dropped;
        record_wait(arrival_us, now_us);
    }

    void drop_head(std::uint64_t now_us)
    {
        record_drop(pending_side_, pending_at(0).arrival_us, now_us);
        pop_head();
    }

    const std::uint64_t threshold_us_;
    const std::uint64_t timeout_us_;
    // After submit() resolves both sides, at most one side can still be pending.
    std::array<std::optional<Pending>, capacity> pending_{};
    std::array<std::optional<std::uint64_t>, 2> latest_arrival_{};
    StereoSide pending_side_ = StereoSide::Left;
    std::size_t head_ = 0;
    std::size_t size_ = 0;
    bool closed_ = false;
    StereoCoordinatorStats stats_{};
};

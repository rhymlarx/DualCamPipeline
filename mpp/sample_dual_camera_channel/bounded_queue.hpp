#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <utility>

enum class QueueResult { Ok, Timeout, Closed };

struct BoundedQueueStats {
    std::size_t depth = 0;
    std::size_t peak = 0;
    std::uint64_t pushed = 0;
    std::uint64_t popped = 0;
    std::uint64_t push_timeouts = 0;
    std::uint64_t dropped_oldest = 0;
    bool closed = false;
};

template <typename T, std::size_t Capacity>
class BoundedQueue {
    static_assert(Capacity > 0);

public:
    using Stats = BoundedQueueStats;

    // A negative timeout waits until the operation can proceed or the queue closes.
    QueueResult push(const T& value, std::chrono::milliseconds timeout = forever)
    {
        return push_impl(value, timeout);
    }

    // On timeout or closure the caller keeps ownership.
    QueueResult push(T&& value, std::chrono::milliseconds timeout = forever)
    {
        return push_impl(std::move(value), timeout);
    }

    // Never waits for a free slot. Closing leaves ownership with the caller.
    QueueResult push_drop_oldest(T&& value)
    {
        T evicted{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stats_.closed) return QueueResult::Closed;
            if (stats_.depth == Capacity) {
                evicted = std::move(items_[head_]);
                head_ = (head_ + 1) % Capacity;
                --stats_.depth;
                ++stats_.dropped_oldest;
            }
            enqueue(std::move(value));
        }
        changed_.notify_all();
        // Destruction returns an evicted frame outside the queue lock.
        return QueueResult::Ok;
    }

    // Closing rejects pushes immediately and allows queued items to drain in FIFO order.
    QueueResult pop(T& value, std::chrono::milliseconds timeout = forever)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!wait(lock, timeout, [this] { return stats_.closed || stats_.depth != 0; }))
            return QueueResult::Timeout;
        if (stats_.depth == 0) return QueueResult::Closed;
        T item = std::move(items_[head_]);
        head_ = (head_ + 1) % Capacity;
        --stats_.depth;
        ++stats_.popped;
        lock.unlock();
        changed_.notify_all();
        // Replacing the caller's previous value may invoke a frame release.
        value = std::move(item);
        return QueueResult::Ok;
    }

    void close()
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stats_.closed = true;
        changed_.notify_all();
    }

    bool wait_closed_for(std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        return wait(lock, timeout, [this] { return stats_.closed; });
    }

    Stats stats() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    static constexpr std::chrono::milliseconds forever{-1};

    template <typename Value>
    QueueResult push_impl(Value&& value, std::chrono::milliseconds timeout)
    {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!wait(lock, timeout, [this] { return stats_.closed || stats_.depth < Capacity; })) {
            ++stats_.push_timeouts;
            return QueueResult::Timeout;
        }
        if (stats_.closed) return QueueResult::Closed;
        enqueue(std::forward<Value>(value));
        lock.unlock();
        changed_.notify_all();
        return QueueResult::Ok;
    }

    template <typename Value>
    void enqueue(Value&& value)
    {
        items_[(head_ + stats_.depth) % Capacity] = std::forward<Value>(value);
        ++stats_.depth;
        ++stats_.pushed;
        if (stats_.depth > stats_.peak) stats_.peak = stats_.depth;
    }

    template <typename Ready>
    bool wait(std::unique_lock<std::mutex>& lock, std::chrono::milliseconds timeout, Ready ready)
    {
        if (timeout.count() < 0) {
            changed_.wait(lock, ready);
            return true;
        }
        return changed_.wait_for(lock, timeout, ready);
    }

    std::array<T, Capacity> items_{};
    std::size_t head_ = 0;
    Stats stats_{};
    mutable std::mutex mutex_;
    std::condition_variable changed_;
};

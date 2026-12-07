#pragma once
#include <array>
#include <cstddef>
#include <mutex>
#include <utility>

// Bounded, lazy recycler. Never waits for a buffer to become available;
// only the short ownership transfer is serialized. No eager audio allocation.
template<class T, size_t Capacity>
class AudioBufferRecycler {
public:
    T Take() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!size_) return T{};
        return std::move(items_[--size_]);
    }
    void Put(T item) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (size_ < Capacity) items_[size_++] = std::move(item);
        // A full recycler lets the incoming item destruct outside the lock.
    }
private:
    std::mutex mutex_;
    std::array<T, Capacity> items_{};
    size_t size_ = 0;
};

#pragma once
#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <utility>

// One connection attempt; main owns admission and continuation, worker owns I/O.
// Cancellation retains ownership until the worker publishes a terminal result.
class ConnectionAttempt {
public:
    using Continuation = std::function<void(bool)>;
    struct Completion {
        Continuation continuation;
        std::string error;
        bool opened = false;
        bool canceled = false;
    };
    bool Begin(Continuation continuation) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (busy_.load()) return false;
        continuation_ = std::move(continuation);
        error_.clear();
        done_ = opened_ = false;
        canceled_.store(false);
        busy_.store(true);
        return true;
    }
    bool Busy() const { return busy_.load(); }
    const std::atomic<bool>& CancelFlag() const { return canceled_; }
    bool Canceling() const { return Busy() && canceled_.load(); }
    void Cancel() { canceled_.store(true); }
    bool RecordError(const std::string& error) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!busy_.load()) return false;
        error_ = error;
        return true;
    }
    void Publish(bool opened) {
        std::lock_guard<std::mutex> lock(mutex_);
        opened_ = opened;
        done_ = true;
    }
    bool Take(Completion& result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!busy_.load() || !done_) return false;
        result = {std::move(continuation_), std::move(error_), opened_, canceled_.load()};
        done_ = false;
        busy_.store(false);
        return true;
    }
private:
    std::mutex mutex_;
    std::atomic<bool> busy_{false}, canceled_{false};
    bool done_ = false, opened_ = false;
    Continuation continuation_;
    std::string error_;
};

#pragma once
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include "audio_activity_lifecycle.h"

// One owner for an accepted speech event. A receipt identifies the exact
// request, not just the speech kind or the current audio/idle state.
enum class SpeechEventResult : uint8_t { Invalid, Pending, Completed, Failed, Canceled, TimedOut, Skipped };
enum class SpeechEventPhase : uint8_t { Queued, Connecting, Playing, Draining };
using SpeechEventReceipt = std::shared_ptr<std::atomic<SpeechEventResult>>;
inline SpeechEventResult SpeechResult(const SpeechEventReceipt& receipt) {
    return receipt ? receipt->load() : SpeechEventResult::Invalid;
}

template<class Kind> class SpeechEventSlot {
public:
    struct Snapshot {
        Kind kind = Kind::None;
        uint32_t id = 0;
        int64_t accepted_us = 0;
        unsigned transport_generation = 0;
        SpeechEventPhase phase = SpeechEventPhase::Queued;
        AudioActivityToken activity;
    };
    Kind CurrentKind() const { return kind_.load(); }
    Snapshot Current() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return current_;
    }
    uint32_t Begin(Kind kind, int64_t now_us, SpeechEventReceipt* receipt = nullptr, AudioActivityToken activity = {}) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (receipt) receipt->reset();
        if (current_.id || kind == Kind::None) return 0;
        if (++next_id_ == 0) ++next_id_;
        current_ = {kind, next_id_, now_us, 0, SpeechEventPhase::Queued, activity};
        if (receipt) {
            receipt_ = std::make_shared<std::atomic<SpeechEventResult>>(SpeechEventResult::Pending);
            *receipt = receipt_;
        }
        kind_.store(kind);
        return current_.id;
    }
    // Only the exact receipt can identify an externally managed event.
    // A terminal/old receipt never identifies a newer event of the same kind.
    uint32_t IdForReceipt(const SpeechEventReceipt& receipt) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return receipt && receipt_ == receipt ? current_.id : 0;
    }
    bool Matches(uint32_t id) const {
        std::lock_guard<std::mutex> lock(mutex_);
        return id != 0 && current_.id == id;
    }
    bool Advance(uint32_t id, SpeechEventPhase phase) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!id || current_.id != id) return false;
        const auto previous = current_.phase;
        if (phase == previous) return true;
        const bool allowed = (previous == SpeechEventPhase::Queued &&
                               (phase == SpeechEventPhase::Connecting || phase == SpeechEventPhase::Playing)) ||
                             (previous == SpeechEventPhase::Connecting && phase == SpeechEventPhase::Playing) ||
                             (previous == SpeechEventPhase::Playing && phase == SpeechEventPhase::Draining);
        if (!allowed) return false;
        current_.phase = phase;
        return true;
    }
    bool BindTransport(uint32_t id, unsigned generation) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!id || current_.id != id) return false;
        current_.transport_generation = generation;
        return true;
    }
    // Called only after owned resources have been released. Stale callbacks
    // cannot finish the next event, even when it has the same kind.
    bool End(uint32_t id, SpeechEventResult result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!id || current_.id != id ||
            result == SpeechEventResult::Invalid || result == SpeechEventResult::Pending ||
            (result == SpeechEventResult::Completed && current_.phase != SpeechEventPhase::Playing &&
             current_.phase != SpeechEventPhase::Draining)) return false;
        current_ = {};
        kind_.store(Kind::None);
        // Readers never observe a terminal receipt before its ownership
        // is released. A new Begin is serialized by the same mutex.
        if (receipt_) receipt_->store(result);
        receipt_.reset();
        return true;
    }
private:
    mutable std::mutex mutex_;
    std::atomic<Kind> kind_{Kind::None};
    Snapshot current_;
    uint32_t next_id_ = 0;
    SpeechEventReceipt receipt_;
};

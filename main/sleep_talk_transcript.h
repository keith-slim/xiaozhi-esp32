#pragma once
#include "speech_event_lifecycle.h"
#include <esp_heap_caps.h>
#include <cstring>
#include <memory>
#include <mutex>
#include <utility>

namespace sleep_transcript {
// Match the existing speak wire limit. Never fall back to internal RAM.
inline constexpr size_t Capacity = 513;
struct FreePsram {
    void operator()(char* p) const { if (p) heap_caps_free(p); }
};
using Text = std::unique_ptr<char, FreePsram>;
inline Text Allocate() {
    return Text(static_cast<char*>(heap_caps_calloc(Capacity, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
}

// Exactly one in-flight/terminal receipt. Only a successful, fully played
// sleep talk may transfer its transcript to the nap controller.
class Capture {
public:
    void Begin(uint32_t id, const SpeechEventReceipt& receipt) {
        std::lock_guard<std::mutex> lock(mutex_);
        ClearLocked();
        if (id && receipt) { id_ = id; receipt_ = receipt; }
    }
    void Start(uint32_t id) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!id || id != id_ || terminal_) return;
        text_.reset();
        used_ = 0;
        invalid_ = false;
        started_ = true;
    }
    void Append(uint32_t id, const char* text) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!id || id != id_ || !started_ || terminal_ || invalid_ || !text || !*text) return;
        const size_t len = std::strlen(text);
        if (len >= Capacity - used_) { InvalidateLocked(); return; }
        if (!text_) text_ = Allocate();
        if (!text_) { InvalidateLocked(); return; }
        std::memcpy(text_.get() + used_, text, len + 1);
        used_ += len;
    }
    void Finish(uint32_t id, SpeechEventResult result) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!id || id != id_) return;
        if (result != SpeechEventResult::Completed || invalid_ || !used_) {
            ClearLocked();
            return;
        }
        terminal_ = true;
    }
    Text Take(const SpeechEventReceipt& receipt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!receipt || receipt != receipt_ || !terminal_ ||
            SpeechResult(receipt) != SpeechEventResult::Completed) return {};
        auto result = std::move(text_);
        ClearLocked();
        return result;
    }
    void Discard(const SpeechEventReceipt& receipt) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (receipt && receipt == receipt_) ClearLocked();
    }
private:
    void InvalidateLocked() { text_.reset(); used_ = 0; invalid_ = true; }
    void ClearLocked() {
        text_.reset(); receipt_.reset(); id_ = 0; used_ = 0;
        started_ = terminal_ = invalid_ = false;
    }
    std::mutex mutex_;
    SpeechEventReceipt receipt_;
    Text text_;
    uint32_t id_ = 0;
    size_t used_ = 0;
    bool started_ = false, terminal_ = false, invalid_ = false;
};
} // namespace sleep_transcript

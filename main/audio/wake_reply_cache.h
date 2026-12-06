#pragma once
#include "audio_activity_lifecycle.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

namespace wake_reply {
inline constexpr unsigned Rate = 24000;
inline constexpr size_t MaxSamples = Rate * 30U;
inline constexpr size_t TextBytes = 129;
struct Pcm {
    int16_t* data = nullptr;
    size_t count = 0;
    Pcm() = default;
    ~Pcm();
    Pcm(const Pcm&) = delete;
    Pcm& operator=(const Pcm&) = delete;
    bool Reserve(size_t samples);
    bool Append(const int16_t* pcm, size_t samples);
private:
    size_t capacity_ = 0;
};
enum class LoadResult { Missing, Found, Unavailable };
struct Ready {
    std::string text;
    std::shared_ptr<const Pcm> pcm;
};
class Cache {
public:
    void Configure(const char* text, bool explicit_save = false);
    const char* Status();
    bool ExplicitPreparation();
    void SetWaitingStatus(const char* status);
    // Only the application idle transport admission gate may start this job.
    bool PreparationRequested();
    bool Start(uint32_t managed_id, std::function<void(AudioActivityResult)> done);
    // SD persistence is independent of transport/PCM admission. Start only
    // from the idle gate; a write already in progress must finish safely.
    bool StartSave();
    bool Busy() const { return busy_.load(); }
    bool Saving() const { return saving_.load(); }
    void Cancel() { cancel_.store(true); }
    Ready Snapshot();
private:
    void Run();
    void RunSave();
    bool Generate(const std::string& text, Pcm& pcm);
    std::mutex mutex_;
    std::string text_, job_text_;
    uint32_t revision_ = 1, job_revision_ = 0, job_managed_id_ = 0;
    bool attempted_ = false;
    bool force_generate_ = false, job_force_generate_ = false;
    const char* status_ = "disabled";
    bool save_pending_ = false;
    uint32_t save_revision_ = 0;
    int64_t save_not_before_us_ = 0;
    Ready ready_;
    std::function<void(AudioActivityResult)> done_;
    std::atomic<bool> busy_{false}, saving_{false}, cancel_{false};
};
} // namespace wake_reply

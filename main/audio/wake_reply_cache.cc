#include "wake_reply_cache.h"
#include "audio_service.h"
#include "opus_stream_format.h"
#include "opus_frame_decoder.h"
#include "speech_text.h"
#include "mcp_server.h"
#include "protocols/websocket_protocol.h"
#include "task_memory.h"
#include <algorithm>
#include <cstring>
#include <deque>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>

// CoreS3 must mount SD via its existing LCD/SD bus arbiter.
extern "C" wake_reply::LoadResult stackchan_wake_reply_load(
    const char*, wake_reply::Pcm&) __attribute__((weak));
extern "C" bool stackchan_wake_reply_save(
    const char*, const wake_reply::Pcm&) __attribute__((weak));

namespace wake_reply {
namespace {
constexpr char TAG[] = "WakeReply";
constexpr int64_t kSaveDelayUs = 5000000;
constexpr int64_t kSaveRetryUs = 30000000;
}
Pcm::~Pcm() { heap_caps_free(data); }
bool Pcm::Reserve(size_t samples) {
    if (!samples || samples > MaxSamples) return false;
    if (samples <= capacity_) return true;
    auto* next = static_cast<int16_t*>(heap_caps_realloc(data, samples * sizeof(int16_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!next) return false;
    data = next;
    capacity_ = samples;
    return true;
}
bool Pcm::Append(const int16_t* pcm, size_t samples) {
    if (!pcm || !samples || count > MaxSamples || samples > MaxSamples - count) return false;
    const size_t needed = count + samples;
    if (needed > capacity_ &&
        !Reserve(std::min(MaxSamples, std::max(needed, std::max<size_t>(Rate, capacity_ * 2))))) return false;
    std::memcpy(data + count, pcm, samples * sizeof(int16_t));
    count = needed;
    return true;
}
void Cache::Configure(const char* text, bool explicit_save) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string value = text && std::strlen(text) < TextBytes ? text : "";
    if (text_ != value) {
        text_ = value;
        ++revision_;
        attempted_ = false;
        force_generate_ = explicit_save;
        status_ = text_.empty() ? "disabled" : "waiting";
        save_pending_ = false;
        save_not_before_us_ = 0;
        ready_ = {};
        Cancel();
    } else if (!text_.empty() && !ready_.pcm && !Busy()) {
        attempted_ = false; // Same saved text permits one further failed attempt.
        if (explicit_save) force_generate_ = true;
        status_ = "waiting";
    }
}
const char* Cache::Status() {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}
bool Cache::ExplicitPreparation() {
    std::lock_guard<std::mutex> lock(mutex_);
    return Busy() ? job_force_generate_ : (force_generate_ && !attempted_ && !text_.empty() && !ready_.pcm);
}
void Cache::SetWaitingStatus(const char* status) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!Busy() && !attempted_ && !text_.empty() && !ready_.pcm) status_ = status;
}
Ready Cache::Snapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_;
}
bool Cache::PreparationRequested() {
    std::lock_guard<std::mutex> lock(mutex_);
    return !Busy() && !Saving() && !attempted_ && !text_.empty() && !ready_.pcm &&
        stackchan_wake_reply_load && stackchan_wake_reply_save;
}
bool Cache::Start(uint32_t managed_id, std::function<void(AudioActivityResult)> done) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (Busy() || Saving() || attempted_ || text_.empty() || ready_.pcm ||
        !stackchan_wake_reply_load || !stackchan_wake_reply_save) return false;
    attempted_ = true;
    job_text_ = text_;
    job_revision_ = revision_;
    job_managed_id_ = managed_id;
    job_force_generate_ = force_generate_;
    status_ = "preparing";
    done_ = std::move(done);
    cancel_.store(false);
    busy_.store(true);
    // Temporary worker: NVS reads, SD reads and speech generation.
    const auto result = task_memory::CreatePreferPsram<Cache, &Cache::Run>(
        "wake_reply", 24 * 1024, this, 3, nullptr, true);
    if (result == task_memory::StackLocation::Failed) {
        busy_.store(false);
        status_ = "failed";
        done_ = {};
        ESP_LOGW(TAG, "[WAKE_REPLY] phase=failed managed_id=%lu reason=task", static_cast<unsigned long>(managed_id));
        return false;
    }
    return true;
}
void Cache::Run() {
    std::string text;
    uint32_t revision, managed_id;
    bool force_generate;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        text = job_text_;
        revision = job_revision_;
        managed_id = job_managed_id_;
        force_generate = job_force_generate_;
    }
    ESP_LOGI(TAG, "[WAKE_REPLY] phase=started managed_id=%lu", static_cast<unsigned long>(managed_id));
    auto audio = std::make_shared<Pcm>();
    const char* result = "failed";
    if (!cancel_.load()) {
        // An explicit changed/retried setting creates a new clip, even if
        // the SD backup contains an older recording of the same phrase.
        const auto loaded = force_generate ? LoadResult::Missing :
            stackchan_wake_reply_load(text.c_str(), *audio);
        if (loaded == LoadResult::Found) result = "loaded";
        else if (!cancel_.load()) {
            // A missing/unavailable SD must not prevent a RAM-only reply.
            // Never append to a previously loaded or partially read clip.
            audio = std::make_shared<Pcm>();
            if (Generate(text, *audio) && !cancel_.load()) result = "generated";
        }
    }
    std::function<void(AudioActivityResult)> done;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool canceled = cancel_.load() || revision != revision_;
        if (!canceled && (std::strcmp(result, "loaded") == 0 ||
                          std::strcmp(result, "generated") == 0)) {
            ready_ = {text, audio};
            status_ = "ready";
            force_generate_ = false;
            save_pending_ = std::strcmp(result, "generated") == 0;
            save_not_before_us_ = save_pending_ ? esp_timer_get_time() + kSaveDelayUs : 0;
        } else if (canceled) result = "canceled";
        // Never overwrite the status of a newer saved phrase with a stale job.
        if (revision == revision_ && !ready_.pcm)
            status_ = canceled ? "canceled" : "failed";
        ESP_LOGI(TAG, "[WAKE_REPLY] phase=%s managed_id=%lu samples=%u", result,
                 static_cast<unsigned long>(managed_id), static_cast<unsigned>(audio->count));
        audio.reset();
        done = std::move(done_);
        busy_.store(false);
    }
    if (done) done(std::strcmp(result, "canceled") == 0 ? AudioActivityResult::Canceled :
        (std::strcmp(result, "loaded") == 0 || std::strcmp(result, "generated") == 0)
            ? AudioActivityResult::Completed : AudioActivityResult::Failed);
}

bool Cache::StartSave() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (Busy() || Saving() || !save_pending_ || !ready_.pcm ||
        !stackchan_wake_reply_save || esp_timer_get_time() < save_not_before_us_) return false;
    save_revision_ = revision_;
    cancel_.store(false);
    saving_.store(true);
    const auto result = task_memory::CreatePreferPsram<Cache, &Cache::RunSave>(
        "wake_reply_sd", 24 * 1024, this, 3, nullptr, true);
    if (result == task_memory::StackLocation::Failed) {
        saving_.store(false);
        save_not_before_us_ = esp_timer_get_time() + kSaveRetryUs;
        ESP_LOGW(TAG, "[WAKE_REPLY] phase=save_failed reason=task");
        return false;
    }
    return true;
}

void Cache::RunSave() {
    Ready clip;
    uint32_t revision;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        revision = save_revision_;
        if (revision == revision_ && save_pending_ && !cancel_.load()) clip = ready_;
    }
    // The immutable PSRAM clip can be played while this worker writes it.
    // Cancellation is checked before entering the SD transaction, never
    // halfway through a verified staged replacement.
    const bool writing = clip.pcm && !cancel_.load();
    bool saved = false;
    if (writing) {
        ESP_LOGI(TAG, "[WAKE_REPLY] phase=save_started samples=%u",
                 static_cast<unsigned>(clip.pcm->count));
        saved = stackchan_wake_reply_save(clip.text.c_str(), *clip.pcm);
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool current = revision == revision_;
        if (current) {
            if (saved) save_pending_ = false;
            save_not_before_us_ = save_pending_ ? esp_timer_get_time() +
                (writing ? kSaveRetryUs : kSaveDelayUs) : 0;
        }
        ESP_LOGI(TAG, "[WAKE_REPLY] phase=%s samples=%u%s",
                 saved ? "saved" : writing ? "save_failed" : "save_deferred",
                 clip.pcm ? static_cast<unsigned>(clip.pcm->count) : 0U,
                 current ? "" : " superseded=1");
        saving_.store(false);
    }
}

bool Cache::Generate(const std::string& text, Pcm& pcm) {
    // S3 uses the original text for the cache key and only strips display
    // decoration from the speech copy. Never alter the configured text.
    char spoken[TextBytes] = {};
    size_t written = 0;
    if (speech_text::ForLiveAudio(text, spoken, sizeof(spoken), written) != speech_text::Result::Ok ||
        !written || pcm.count != 0) return false;
    // Reuse ordinary WebSocket framing and the shared Opus decoder routine.
    // A bounded queue separates TCP callbacks from this cancellable worker.
    std::mutex mutex;
    std::deque<std::unique_ptr<AudioStreamPacket>> packets;
    // S3 handles discovery on the session owner, not on the receive task.
    std::deque<CJsonUniquePtr> mcp_messages;
    bool started = false, stopped = false, failed = false, disconnected = false;
    WebsocketProtocol socket;
    socket.OnIncomingAudio([&](std::unique_ptr<AudioStreamPacket> packet) {
        std::lock_guard<std::mutex> lock(mutex);
        if (cancel_.load() || failed || !started || stopped) return;
        if (!packet || packets.size() >= 32 || packet->sample_rate != Rate ||
            packet->payload.empty() || packet->payload.size() > 4096) {
            failed = true;
            return;
        }
        packets.push_back(std::move(packet));
    });
    socket.OnIncomingJson([&](const cJSON* root) {
        auto* type = cJSON_GetObjectItem(root, "type");
        if (!cJSON_IsString(type)) return;
        std::lock_guard<std::mutex> lock(mutex);
        if (cancel_.load() || failed) return;
        if (std::strcmp(type->valuestring, "mcp") == 0) {
            auto* payload = cJSON_GetObjectItem(root, "payload");
            if (!cJSON_IsObject(payload)) return;
            CJsonUniquePtr copy(cJSON_Duplicate(payload, true));
            if (!copy || mcp_messages.size() >= 8) {
                failed = true;
                return;
            }
            mcp_messages.push_back(std::move(copy));
            return;
        }
        auto* state = cJSON_GetObjectItem(root, "state");
        if (!cJSON_IsString(state)) return;
        if (std::strcmp(type->valuestring, "tts") == 0) {
            if (std::strcmp(state->valuestring, "start") == 0) {
                if (started) failed = true;
                started = true;
            } else if (std::strcmp(state->valuestring, "stop") == 0) {
                if (!started) failed = true;
                stopped = true;
            }
        } else if (std::strcmp(type->valuestring, "speak") == 0 &&
                   (std::strcmp(state->valuestring, "error") == 0 ||
                    std::strcmp(state->valuestring, "skipped") == 0)) failed = true;
    });
    socket.OnAudioChannelClosed([&]() {
        std::lock_guard<std::mutex> lock(mutex);
        disconnected = true;
    });
    if (cancel_.load() || !socket.OpenForWakeReply(cancel_) || cancel_.load()) return false;
    const int duration = socket.server_frame_duration();
    if (socket.server_sample_rate() != Rate || !IsOpusDecodeFormatSupported(Rate, duration)) return false;
    void* decoder = nullptr;
    if (OpenOpusFrameDecoder(Rate, duration, &decoder) != ESP_AUDIO_ERR_OK || !decoder) {
        if (decoder) esp_opus_dec_close(decoder);
        return false;
    }
    const size_t frame_samples = Rate * duration / 1000;
    auto* decoded = static_cast<int16_t*>(heap_caps_malloc(frame_samples * sizeof(int16_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    bool ok = false;
    if (decoded && !cancel_.load() && socket.SendAnnouncement("test", spoken)) {
        const int64_t deadline = esp_timer_get_time() + 75000000LL;
        while (!cancel_.load() && esp_timer_get_time() < deadline) {
            std::unique_ptr<AudioStreamPacket> packet;
            CJsonUniquePtr mcp;
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (failed) break;
                if (!mcp_messages.empty()) {
                    mcp = std::move(mcp_messages.front());
                    mcp_messages.pop_front();
                } else if (!packets.empty()) {
                    packet = std::move(packets.front());
                    packets.pop_front();
                } else if (stopped) {
                    ok = pcm.count != 0;
                    break;
                } else if (disconnected) break;
            }
            if (mcp) {
                // Discovery uses the real registered tool inventory, as in S3.
                // Do not install camera credentials from this temporary socket.
                auto* method = cJSON_GetObjectItem(mcp.get(), "method");
                if (cJSON_IsString(method) &&
                    std::strcmp(method->valuestring, "initialize") == 0) {
                    auto* params = cJSON_GetObjectItem(mcp.get(), "params");
                    if (cJSON_IsObject(params))
                        cJSON_DeleteItemFromObject(params, "capabilities");
                }
                // DoToolCall checks this guard before executing or scheduling
                // any tool, including user-only tools. Replies stay on this socket.
                if (!cancel_.load()) McpServer::GetInstance().ParseMessage(mcp.get(),
                    [&](const std::string& response) {
                        if (!cancel_.load()) socket.SendMcpMessage(response);
                    }, []() { return false; });
                continue;
            }
            if (!packet) {
                vTaskDelay(pdMS_TO_TICKS(10) + 1);
                continue;
            }
            if (packet->frame_duration != duration) break;
            size_t samples = 0;
            int error = 0;
            if (!DecodeOpusFrame(decoder, packet->payload.data(), packet->payload.size(),
                                 decoded, frame_samples, samples, error) ||
                !pcm.Append(decoded, samples)) {
                ESP_LOGW(TAG, "Wake reply PCM decode/append failed: %d", error);
                break;
            }
        }
    }
    socket.CloseAudioChannel();
    {
        std::lock_guard<std::mutex> lock(mutex);
        ok = ok && !failed && stopped && packets.empty();
    }
    heap_caps_free(decoded);
    esp_opus_dec_close(decoder);
    return ok && !cancel_.load();
}
} // namespace wake_reply

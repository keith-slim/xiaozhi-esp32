#include "wake_reply_cache.h"
#include "audio_service.h"
#include "opus_stream_format.h"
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
void Cache::Configure(const char* text) {
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string value = text && std::strlen(text) < TextBytes ? text : "";
    if (text_ != value) {
        text_ = value;
        ++revision_;
        attempted_ = false;
        save_pending_ = false;
        save_not_before_us_ = 0;
        ready_ = {};
        Cancel();
    } else if (!ready_.pcm && !Busy()) {
        attempted_ = false; // Same saved text permits one further failed attempt.
    }
}
Ready Cache::Snapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_;
}
bool Cache::Start(std::function<void()> done) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (Busy() || Saving() || attempted_ || text_.empty() || ready_.pcm ||
        !stackchan_wake_reply_load || !stackchan_wake_reply_save) return false;
    attempted_ = true;
    job_text_ = text_;
    job_revision_ = revision_;
    done_ = std::move(done);
    cancel_.store(false);
    busy_.store(true);
    // Temporary worker: NVS reads, SD reads and speech generation.
    const auto result = task_memory::CreatePreferPsram<Cache, &Cache::Run>(
        "wake_reply", 24 * 1024, this, 3, nullptr, true);
    if (result == task_memory::StackLocation::Failed) {
        busy_.store(false);
        done_ = {};
        ESP_LOGW(TAG, "[WAKE_REPLY] phase=failed reason=task");
        return false;
    }
    return true;
}
void Cache::Run() {
    std::string text;
    uint32_t revision;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        text = job_text_;
        revision = job_revision_;
    }
    ESP_LOGI(TAG, "[WAKE_REPLY] phase=started");
    auto audio = std::make_shared<Pcm>();
    const char* result = "failed";
    if (!cancel_.load()) {
        const auto loaded = stackchan_wake_reply_load(text.c_str(), *audio);
        if (loaded == LoadResult::Found) result = "loaded";
        else if (!cancel_.load()) {
            // A missing/unavailable SD must not prevent a RAM-only reply.
            // Never append to a previously loaded or partially read clip.
            audio = std::make_shared<Pcm>();
            if (Generate(text, *audio) && !cancel_.load()) result = "generated";
        }
    }
    std::function<void()> done;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool canceled = cancel_.load() || revision != revision_;
        if (!canceled && (std::strcmp(result, "loaded") == 0 ||
                          std::strcmp(result, "generated") == 0)) {
            ready_ = {text, audio};
            save_pending_ = std::strcmp(result, "generated") == 0;
            save_not_before_us_ = save_pending_ ? esp_timer_get_time() + kSaveDelayUs : 0;
        } else if (canceled) result = "canceled";
        ESP_LOGI(TAG, "[WAKE_REPLY] phase=%s samples=%u", result,
                 static_cast<unsigned>(audio->count));
        audio.reset();
        done = std::move(done_);
        busy_.store(false);
    }
    if (done) done();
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
    // Existing WebSocket test utterance, with no microphone, speaker or MCP.
    // A bounded queue separates the TCP callback from the decoder worker.
    std::mutex mutex;
    std::deque<std::unique_ptr<AudioStreamPacket>> packets;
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
        auto* state = cJSON_GetObjectItem(root, "state");
        if (!cJSON_IsString(type) || !cJSON_IsString(state)) return;
        std::lock_guard<std::mutex> lock(mutex);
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
    esp_opus_dec_cfg_t config = {
        .sample_rate = Rate, .channel = ESP_AUDIO_MONO,
        .frame_duration = static_cast<esp_opus_dec_frame_duration_t>(AS_OPUS_GET_FRAME_DRU_ENUM(duration)),
        .self_delimited = false,
    };
    void* decoder = nullptr;
    if (esp_opus_dec_open(&config, sizeof(config), &decoder) != ESP_AUDIO_ERR_OK || !decoder) return false;
    const size_t frame_samples = Rate * duration / 1000;
    auto* decoded = static_cast<int16_t*>(heap_caps_malloc(frame_samples * sizeof(int16_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    bool ok = false;
    if (decoded && !cancel_.load() && socket.SendAnnouncement("test", text)) {
        const int64_t deadline = esp_timer_get_time() + 75000000LL;
        while (!cancel_.load() && esp_timer_get_time() < deadline) {
            std::unique_ptr<AudioStreamPacket> packet;
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (failed) break;
                if (!packets.empty()) {
                    packet = std::move(packets.front());
                    packets.pop_front();
                } else if (stopped) {
                    ok = pcm.count != 0;
                    break;
                } else if (disconnected) break;
            }
            if (!packet) {
                vTaskDelay(pdMS_TO_TICKS(10) + 1);
                continue;
            }
            if (packet->frame_duration != duration) break;
            esp_audio_dec_in_raw_t raw = {
                .buffer = packet->payload.data(),
                .len = static_cast<uint32_t>(packet->payload.size()),
                .consumed = 0, .frame_recover = ESP_AUDIO_DEC_RECOVERY_NONE,
            };
            esp_audio_dec_out_frame_t out = {
                .buffer = reinterpret_cast<uint8_t*>(decoded),
                .len = static_cast<uint32_t>(frame_samples * sizeof(int16_t)),
                .decoded_size = 0,
            };
            esp_audio_dec_info_t info = {};
            if (esp_opus_dec_decode(decoder, &raw, &out, &info) != ESP_AUDIO_ERR_OK ||
                out.decoded_size == 0 || out.decoded_size > frame_samples * sizeof(int16_t) ||
                out.decoded_size % sizeof(int16_t) ||
                !pcm.Append(decoded, out.decoded_size / sizeof(int16_t))) break;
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

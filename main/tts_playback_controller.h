#pragma once
#include "audio_service.h"
#include <deque>
#include <cstring>
#include <esp_log.h>
#include <esp_timer.h>

// Owns receive/start buffering, the decoder admission boundary and diagnostics.
// The Application remains the authority on device state and speech ownership.
class TtsPlaybackController {
public:
    explicit TtsPlaybackController(AudioService& audio_service) : audio_service_(audio_service) {}
    void Prepare() {
        Report("replaced", true);
        std::lock_guard<std::mutex> lock(pending_tts_audio_mutex_);
        pending_tts_audio_.clear();
        tts_start_pending_ = true;
        audio_service_.BeginPlaybackDiagnostics();
        tts_diag_ = {};
        tts_diag_.active = true;
        tts_diag_.started_us = esp_timer_get_time();
    }
    
    template<class IsSpeaking>
    void Receive(std::unique_ptr<AudioStreamPacket> packet, IsSpeaking is_speaking) {
        if (!packet) return;
        const int64_t entered = esp_timer_get_time();
        std::lock_guard<std::mutex> lock(pending_tts_audio_mutex_);
        const auto lock_us = static_cast<uint32_t>(esp_timer_get_time() - entered);
        if (tts_diag_.active) {
            ++tts_diag_.received;
            if (lock_us > tts_diag_.lock_max_us) tts_diag_.lock_max_us = lock_us;
            if (tts_diag_.last_rx_us) {
                const auto gap = static_cast<uint32_t>((entered - tts_diag_.last_rx_us) / 1000);
                if (gap > tts_diag_.rx_gap_max_ms) tts_diag_.rx_gap_max_ms = gap;
            }
            tts_diag_.last_rx_us = entered;
        }
        if (!tts_start_pending_) {
            if (is_speaking()) {
                // Never block the shared TCP receive task on a full audio queue.
                const bool accepted = audio_service_.PushPacketToDecodeQueue(std::move(packet));
                if (tts_diag_.active) {
                    if (accepted) ++tts_diag_.accepted;
                    else ++tts_diag_.dropped;
                }
            } else if (tts_diag_.active) {
                ++tts_diag_.outside_state;
            }
        } else {
            static constexpr size_t kMaxPendingTtsPackets = 16;
            if (pending_tts_audio_.size() >= kMaxPendingTtsPackets) {
                if (tts_diag_.active) ++tts_diag_.dropped;
            } else {
                pending_tts_audio_.push_back(std::move(packet));
                if (pending_tts_audio_.size() > tts_diag_.pending_peak)
                    tts_diag_.pending_peak = pending_tts_audio_.size();
            }
        }
        const auto elapsed = static_cast<uint32_t>(esp_timer_get_time() - entered);
        if (tts_diag_.active && elapsed > tts_diag_.callback_max_us) tts_diag_.callback_max_us = elapsed;
    }
    
    template<class IsLocal, class IsSpeaking, class StartSpeaking>
    void Activate(IsLocal is_local, IsSpeaking is_speaking, StartSpeaking start_speaking) {
        std::unique_lock<std::mutex> lock(pending_tts_audio_mutex_);
        if (is_local()) {
            tts_start_pending_ = false;
            pending_tts_audio_.clear();
            return;
        }
        if (!is_speaking()) {
            if (!start_speaking()) {
                tts_start_pending_ = false;
                tts_diag_.dropped += pending_tts_audio_.size();
                pending_tts_audio_.clear();
                lock.unlock();
                Report("state_rejected", true);
                return;
            }
            // Reset before releasing buffered audio. The deferred state handler
            // runs later and would otherwise discard the first packets.
            audio_service_.ResetDecoder();
        }
        while (!pending_tts_audio_.empty()) {
            if (!audio_service_.PushPacketToDecodeQueue(std::move(pending_tts_audio_.front()))) {
                if (tts_diag_.active) ++tts_diag_.dropped;
            } else if (tts_diag_.active) {
                ++tts_diag_.accepted;
            }
            pending_tts_audio_.pop_front();
        }
        tts_start_pending_ = false;
    }
    
    void Clear() {
        std::lock_guard<std::mutex> lock(pending_tts_audio_mutex_);
        tts_start_pending_ = false;
        pending_tts_audio_.clear();
    }
    
    void Report(const char* phase, bool finish = false) {
        TtsDiagnostics rx;
        PlaybackDiagnostics playback;
        int64_t now = 0;
        unsigned pending = 0;
        {
            std::lock_guard<std::mutex> lock(pending_tts_audio_mutex_);
            if (!tts_diag_.active) return;
            playback = audio_service_.GetPlaybackDiagnostics();
            now = esp_timer_get_time();
            pending = pending_tts_audio_.size();
            if (std::strcmp(phase, "stall") == 0) {
                const int64_t last = playback.last_output_us ? playback.last_output_us : tts_diag_.started_us;
                if (now - last < 2000000) {
                    tts_diag_.stall_reported = false;
                    return;
                }
                if (tts_diag_.stall_reported) return;
                tts_diag_.stall_reported = true;
            }
            rx = tts_diag_;
            if (finish) tts_diag_.active = false;
        }
        // Two compact lines fit the existing serial/event-log pipeline. No speech text or secrets.
        ESP_LOGI("Application", "[TTS_DIAG] phase=%s elapsed=%lu rx=%u accepted=%u drop=%u outside=%u pending=%u/%u rx_idle=%lu gap=%u cb_us=%u lock_us=%u",
                 phase, (unsigned long)((now-rx.started_us)/1000), (unsigned)rx.received,
                 (unsigned)rx.accepted, (unsigned)rx.dropped, (unsigned)rx.outside_state,
                 pending, (unsigned)rx.pending_peak,
                 (unsigned long)((now-(rx.last_rx_us ? rx.last_rx_us : rx.started_us))/1000),
                 (unsigned)rx.rx_gap_max_ms, (unsigned)rx.callback_max_us, (unsigned)rx.lock_max_us);
        ESP_LOGI("Application", "[TTS_PCM_DIAG] phase=%s decoded=%u fail=%u stale=%u output=%u idle=%lu decode_us=%u output_us=%u gap=%u dq=%u pq=%u busy=%u/%u",
                 phase, (unsigned)playback.decoded, (unsigned)playback.decode_failed,
                 (unsigned)playback.decode_stale, (unsigned)playback.output,
                 (unsigned long)((now-(playback.last_output_us ? playback.last_output_us : rx.started_us))/1000),
                 (unsigned)playback.decode_max_us, (unsigned)playback.output_max_us,
                 (unsigned)playback.output_gap_max_ms, (unsigned)playback.decode_queued,
                 (unsigned)playback.pcm_queued, (unsigned)playback.decoding, (unsigned)playback.outputting);
    }
private:
    AudioService& audio_service_;
    std::mutex pending_tts_audio_mutex_;
    std::deque<std::unique_ptr<AudioStreamPacket>> pending_tts_audio_;
    bool tts_start_pending_ = false;
    // Protected by pending_tts_audio_mutex_; no per-packet allocations or logs.
    struct TtsDiagnostics {
        bool active = false, stall_reported = false;
        int64_t started_us = 0, last_rx_us = 0;
        uint32_t received = 0, accepted = 0, dropped = 0, outside_state = 0;
        uint32_t pending_peak = 0, rx_gap_max_ms = 0, callback_max_us = 0, lock_max_us = 0;
    } tts_diag_;
};

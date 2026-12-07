#pragma once
#include "audio_activity_lifecycle.h"
#include "conversation_remark_gate.h"
#include "protocol.h"
#include <mutex>
#include <string>
#include <utility>

// Main-task conversation state, with a separately synchronized remark gate
// (the UI task can request a due remark). No additional lifecycle or task.
class ConversationSession {
public:
    AudioActivityToken activity;
    AudioActivityResult result = AudioActivityResult::Completed;
    ListeningMode listening_mode = kListeningModeAutoStop;
    bool quiet_end_pending = false;
    bool quiet_farewell_on_listen = false;
    bool play_popup_on_listening = false;
    bool pending_listening_start = false;
    unsigned normal_tts_generation = 0;
    std::string tts_remark_session;

    template<class BeginActivity>
    bool Begin(BeginActivity begin) {
        if (!activity) {
            activity = begin();
            result = AudioActivityResult::Completed;
        }
        return static_cast<bool>(activity);
    }
    template<class EndActivity>
    void End(AudioActivityResult outcome, EndActivity end) {
        end(activity, outcome);
        activity = {};
    }
    void ClearRemark() {
        std::lock_guard<std::mutex> lock(remark_mutex_);
        remark_.Clear();
    }
    void OnIdle(uint64_t now_ms, uint32_t delay_ms) {
        std::lock_guard<std::mutex> lock(remark_mutex_);
        remark_.OnIdle(now_ms, delay_ms);
    }
    template<class Eligible>
    std::string TakeRemark(uint64_t now_ms, Eligible eligible, bool quiet) {
        std::lock_guard<std::mutex> lock(remark_mutex_);
        return remark_.Take(now_ms, eligible(), quiet);
    }
    void ConfirmRemark() {
        std::lock_guard<std::mutex> lock(remark_mutex_);
        remark_.ConfirmPlayback(std::move(tts_remark_session));
    }
    void ClearTtsAuthorization() {
        normal_tts_generation = 0;
        tts_remark_session.clear();
    }
private:
    std::mutex remark_mutex_;
    ConversationRemarkGate remark_;
};

#include "protocol.h"
#include "assets.h"

#include <chrono>
#include <esp_log.h>

#define TAG "Protocol"

namespace {
using JsonObject = std::unique_ptr<cJSON, decltype(&cJSON_Delete)>;

JsonObject NewMessage(const char* type, const std::string* session = nullptr) {
    JsonObject message(cJSON_CreateObject(), cJSON_Delete);
    if (!message || !cJSON_AddStringToObject(message.get(), "type", type) ||
        (session && !cJSON_AddStringToObject(message.get(), "session_id", session->c_str()))) {
        message.reset();
    }
    return message;
}
}  // namespace

void Protocol::AddTextFontCapabilities(cJSON* root) {
    auto capability = Assets::GetInstance().text_font_capability();
    cJSON* features = cJSON_GetObjectItem(root, "features");
    if (cJSON_IsObject(features)) {
        cJSON_AddBoolToObject(features, "glyph_push", capability.glyph_push);
    }

    if (!capability.glyph_push) {
        return;
    }
    cJSON* font = cJSON_CreateObject();
    cJSON_AddStringToObject(font, "bundle", capability.bundle.c_str());
    cJSON_AddStringToObject(font, "charset", capability.charset.c_str());
    cJSON_AddNumberToObject(font, "size", capability.size);
    cJSON_AddNumberToObject(font, "bpp", capability.bpp);
    cJSON_AddItemToObject(root, "text_font", font);
}

void Protocol::OnIncomingJson(std::function<void(const cJSON* root)> callback) {
    on_incoming_json_ = callback;
}

void Protocol::OnIncomingAudio(
    std::function<void(std::unique_ptr<AudioStreamPacket> packet)> callback) {
    on_incoming_audio_ = callback;
}

void Protocol::OnAudioChannelOpened(std::function<void()> callback) {
    on_audio_channel_opened_ = callback;
}

void Protocol::OnAudioChannelClosed(std::function<void()> callback) {
    on_audio_channel_closed_ = callback;
}

void Protocol::OnNetworkError(std::function<void(const std::string& message)> callback) {
    on_network_error_ = callback;
}

void Protocol::OnConnected(std::function<void()> callback) { on_connected_ = callback; }

void Protocol::OnDisconnected(std::function<void()> callback) { on_disconnected_ = callback; }

void Protocol::SetError(const std::string& message) {
    error_occurred_ = true;
    if (on_network_error_ != nullptr) {
        on_network_error_(message);
    }
}

void Protocol::SetError(const std::string& message, const std::string& detail) {
    if (detail.empty()) {
        SetError(message);
        return;
    }
    SetError(message + "\n" + detail);
}

bool Protocol::SendJson(const cJSON* message) {
    std::unique_ptr<char, decltype(&cJSON_free)> data(cJSON_PrintUnformatted(message), cJSON_free);
    return data && SendText(data.get());
}

void Protocol::SendAbortSpeaking(AbortReason reason) {
    const auto message = NewMessage("abort", &session_id_);
    if (message && (reason != kAbortReasonWakeWordDetected ||
                    cJSON_AddStringToObject(message.get(), "reason", "wake_word_detected"))) {
        SendJson(message.get());
    }
}

void Protocol::SendWakeWordDetected(const std::string& wake_word) {
    const auto message = NewMessage("listen", &session_id_);
    if (message && cJSON_AddStringToObject(message.get(), "state", "detect") &&
        cJSON_AddStringToObject(message.get(), "text", wake_word.c_str())) {
        SendJson(message.get());
    }
}

void Protocol::SendStartListening(ListeningMode mode) {
    const auto message = NewMessage("listen", &session_id_);
    const char* mode_name = mode == kListeningModeRealtime ? "realtime" :
                            mode == kListeningModeAutoStop ? "auto" : "manual";
    if (message && cJSON_AddStringToObject(message.get(), "state", "start") &&
        cJSON_AddStringToObject(message.get(), "mode", mode_name)) {
        SendJson(message.get());
    }
}

void Protocol::SendStopListening() {
    const auto message = NewMessage("listen", &session_id_);
    if (message && cJSON_AddStringToObject(message.get(), "state", "stop")) {
        SendJson(message.get());
    }
}

bool Protocol::SendAnnouncement(const std::string& kind, const std::string& text) {
    return SendAnnouncement(kind, text.c_str());
}

bool Protocol::SendAnnouncement(const std::string& kind, const char* text) {
    const auto message = NewMessage("speak");
    return text && message && cJSON_AddStringToObject(message.get(), "kind", kind.c_str()) &&
           cJSON_AddStringToObject(message.get(), "text", text) && SendJson(message.get());
}

void Protocol::SendMcpMessage(const std::string& payload) {
    const auto message = NewMessage("mcp", &session_id_);
    if (message && cJSON_AddRawToObject(message.get(), "payload", payload.c_str())) {
        SendJson(message.get());
    }
}

bool Protocol::IsTimeout() const {
    const int kTimeoutSeconds = 120;
    const int64_t last_us = last_incoming_time_us_.load(std::memory_order_relaxed);
    if (last_us == 0) return false;
    const int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    const int64_t duration_seconds = (now_us - last_us) / 1000000;
    bool timeout = duration_seconds > kTimeoutSeconds;
    if (timeout) {
        ESP_LOGE(TAG, "Channel timeout %ld seconds", (long)duration_seconds);
    }
    return timeout;
}

void Protocol::MarkIncoming() {
    const int64_t now_us = std::chrono::duration_cast<std::chrono::microseconds>(
                               std::chrono::steady_clock::now().time_since_epoch())
                               .count();
    last_incoming_time_us_.store(now_us, std::memory_order_relaxed);
}

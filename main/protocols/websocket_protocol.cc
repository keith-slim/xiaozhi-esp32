#include "websocket_protocol.h"
#include "websocket_connect_policy.h"
#include "application.h"
#include "audio/opus_stream_format.h"
#include "board.h"
#include "settings.h"
#if CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
#include "audio/conversation_audio_settings.h"
#endif
#include "system_info.h"

#include <esp_log.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <arpa/inet.h>
#include <cJSON.h>
#include <cstring>
#include <cerrno>
#include <lwip/sockets.h>
#include <lwip/opt.h>
#include <freertos/task.h>
#include "assets/lang_config.h"

// Optional StackChan-specific schedule hook. Other Xiaozhi boards remain unchanged.
extern "C" bool stackchan_wake_groggy_active() __attribute__((weak));
// Optional StackChan reference facts, encoded as ASCII base64 for WS headers.
// Standard Xiaozhi boards keep the existing handshake unchanged.
extern "C" bool stackchan_ws_environment_context(char* output, size_t capacity) __attribute__((weak));

#define TAG "WS"

namespace {
// Read-only snapshot of lwIP descriptors; concurrent opens/closes may change
// the count during the scan. SO_TYPE does not consume pending socket errors.
void LogSocketUsage(const char* phase) {
#if defined(CONFIG_LWIP_MAX_SOCKETS) && defined(LWIP_SOCKET_OFFSET)
    const int saved_errno = errno;
    unsigned used = 0;
    unsigned unknown = 0;
    for (int fd = LWIP_SOCKET_OFFSET; fd < LWIP_SOCKET_OFFSET + CONFIG_LWIP_MAX_SOCKETS; ++fd) {
        int type = 0;
        socklen_t size = sizeof(type);
        if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) == 0) {
            ++used;
        } else if (errno != EBADF && errno != ENOTSOCK) {
            ++unknown;
        }
    }
    ESP_LOGI(TAG, "[WS_SOCKET_DIAG] phase=%s used=%u max=%u unknown=%u",
             phase, used, (unsigned)CONFIG_LWIP_MAX_SOCKETS, unknown);
    errno = saved_errno;
#endif
}
}  // namespace

WebsocketProtocol::WebsocketProtocol() { event_group_handle_ = xEventGroupCreate(); }

WebsocketProtocol::~WebsocketProtocol() {
    // Mark the transport as intentionally closed before its callbacks run.
    // This must happen while the protocol callback members are still alive.
    CloseAudioChannel();
    vEventGroupDelete(event_group_handle_);
}

bool WebsocketProtocol::Start() {
    // Only connect to server when audio channel is needed
    return true;
}

bool WebsocketProtocol::SendAudio(std::unique_ptr<AudioStreamPacket> packet) {
    return SendAudioRetained(packet);
}

bool WebsocketProtocol::SendAudioRetained(std::unique_ptr<AudioStreamPacket>& packet) {
    if (!packet) return false;
    auto socket = SocketSnapshot();
    if (!socket || !IsAudioChannelOpened()) {
        return false;
    }

    const int version = version_.load();
    if (version == 2) {
        std::string serialized;
        serialized.resize(sizeof(BinaryProtocol2) + packet->payload.size());
        auto bp2 = (BinaryProtocol2*)serialized.data();
        bp2->version = htons(version);
        bp2->type = 0;
        bp2->reserved = 0;
        bp2->timestamp = htonl(packet->timestamp);
        bp2->payload_size = htonl(packet->payload.size());
        memcpy(bp2->payload, packet->payload.data(), packet->payload.size());

        return socket->Send(serialized.data(), serialized.size(), true);
    } else if (version == 3) {
        std::string serialized;
        serialized.resize(sizeof(BinaryProtocol3) + packet->payload.size());
        auto bp3 = (BinaryProtocol3*)serialized.data();
        bp3->type = 0;
        bp3->reserved = 0;
        bp3->payload_size = htons(packet->payload.size());
        memcpy(bp3->payload, packet->payload.data(), packet->payload.size());

        return socket->Send(serialized.data(), serialized.size(), true);
    } else {
        return socket->Send(packet->payload.data(), packet->payload.size(), true);
    }
}

bool WebsocketProtocol::SendText(const std::string& text) {
    auto socket = SocketSnapshot();
    if (!socket || !socket->IsConnected()) {
        return false;
    }

    if (!socket->Send(text)) {
        ESP_LOGE(TAG, "Failed to send text: %s", text.c_str());
        if (report_connect_errors_) {
            SetError(Lang::Strings::SERVER_ERROR);
        }
        return false;
    }

    return true;
}

std::shared_ptr<WebSocket> WebsocketProtocol::SocketSnapshot() const {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    return websocket_;
}

std::shared_ptr<WebSocket> WebsocketProtocol::ExchangeSocket(std::shared_ptr<WebSocket> socket) {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    websocket_.swap(socket);
    return socket;
}

bool WebsocketProtocol::HasTransport() const {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    return static_cast<bool>(websocket_);
}
bool WebsocketProtocol::HasConnectedTransport() const {
    std::lock_guard<std::mutex> lock(socket_mutex_);
    return websocket_ && websocket_->IsConnected();
}
bool WebsocketProtocol::IsAudioChannelOpened() const {
    const unsigned generation = ready_generation_.load();
    if (!generation || generation != websocket_generation_.load()) return false;
    std::lock_guard<std::mutex> lock(socket_mutex_);
    return websocket_ && websocket_->IsConnected() && !error_occurred_ && !IsTimeout() &&
           ready_generation_.load() == generation && websocket_generation_.load() == generation;
}

void WebsocketProtocol::CloseAudioChannel(bool send_goodbye) {
    (void)send_goodbye;  // WebSocket disconnect delivers the regular close callback.
    {
        std::lock_guard<std::mutex> lock(hello_mutex_);
        if (intentional_close_) intentional_close_->store(true);
        ready_generation_.store(0);
        xEventGroupClearBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT);
    }
    auto socket = ExchangeSocket(nullptr);
    if (socket) {
        socket.reset();
        LogSocketUsage("after_close");
    }
}

bool WebsocketProtocol::OpenAudioChannel() {
    return OpenAudioChannelInternal(true);
}

bool WebsocketProtocol::ReconnectAudioChannel() {
    return OpenAudioChannelInternal(false);
}

bool WebsocketProtocol::OpenForWakeReply(const std::atomic<bool>& cancel) {
    return OpenAudioChannelInternal(false, &cancel, true);
}

bool WebsocketProtocol::OpenCancelable(bool report_errors, const std::atomic<bool>& cancel) {
    return OpenAudioChannelInternal(report_errors, &cancel, false);
}

void WebsocketProtocol::WakeOpenWait() {
    xEventGroupSetBits(event_group_handle_, WEBSOCKET_PROTOCOL_CANCEL_OPEN_EVENT);
}

void WebsocketProtocol::RetireTransportBeforeOpen() {
    // Called by the application owner, before starting the worker. An old
    // queued Pong can never retain a socket across this owner-side retirement.
    if (HasTransport()) DiscardFailedAttempt(websocket_generation_.load());
}

bool WebsocketProtocol::OpenAudioChannelInternal(bool report_errors, const std::atomic<bool>* cancel, bool wake_reply) {
    if (cancel && cancel->load()) return false;
    const int64_t connection_started_us = esp_timer_get_time();
    // Diagnostics only: never modify allocation, socket, or timeout behavior.
    const auto log_connect_memory = [connection_started_us](const char* phase) {
        ESP_LOGI(TAG, "[WS_MEM_DIAG] phase=%s elapsed_ms=%lu internal=%u largest=%u min_internal=%u psram=%u",
                 phase,
                 static_cast<unsigned long>((esp_timer_get_time() - connection_started_us) / 1000),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    };
    // Invalidate old hello metadata under the same lock that publishes it.
    // Release the lock before destroying the old socket, which can join its reader.
    unsigned generation;
    {
        std::lock_guard<std::mutex> lock(hello_mutex_);
        generation = websocket_generation_.fetch_add(1) + 1;
        ready_generation_.store(0);
        xEventGroupClearBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT | WEBSOCKET_PROTOCOL_CANCEL_OPEN_EVENT);
        if (intentional_close_) intentional_close_->store(true);
    }
    ExchangeSocket(nullptr).reset();
    // Do not create the socket, headers or their lazily-initialized
    // mutexes/semaphores while internal RAM is drained (face tracking
    // first load). Wait briefly for transient pressure to settle;
    // on timeout fail cleanly so a later attempt can reconnect.
    {
        const int64_t deadline = esp_timer_get_time() +
            static_cast<int64_t>(websocket_connect_policy::kMemoryWaitTimeoutMs) * 1000;
        while (!websocket_connect_policy::HasConnectMemory(
                   heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                   heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT))) {
            if ((cancel && cancel->load()) || esp_timer_get_time() >= deadline) {
                ESP_LOGE(TAG, "Insufficient internal RAM for websocket connect: free=%u largest=%u",
                         (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                         (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
                if (report_errors && !(cancel && cancel->load())) {
                    SetError(Lang::Strings::SERVER_NOT_CONNECTED);
                }
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(websocket_connect_policy::kMemoryWaitPollMs));
        }
    }
    session_id_.clear();
    server_sample_rate_ = 24000;
    server_frame_duration_ = OPUS_FRAME_DURATION_MS;
    last_incoming_time_us_.store(0);
    report_connect_errors_ = report_errors;

    Settings settings("websocket", false);
    std::string url = settings.GetString("url");
    std::string token = settings.GetString("token");
    int version = settings.GetInt("version");
    if (version != 0) {
        version_ = version;
    }

    error_occurred_ = false;
    log_connect_memory("before_socket_create");
    LogSocketUsage("before_connect");

    auto network = Board::GetInstance().GetNetwork();
    std::shared_ptr<WebSocket> socket = network->CreateWebSocket(1);
    log_connect_memory(socket ? "socket_created" : "socket_create_failed");
    if (!socket) {
        ESP_LOGE(TAG, "Failed to create websocket");
        return false;
    }
    // nothrow: under memory pressure these must fail the attempt, not
    // throw through the connection worker.
    std::shared_ptr<std::atomic<bool>> intentional_close(
        new (std::nothrow) std::atomic<bool>(false));
    std::shared_ptr<std::atomic<bool>> disconnect_notified(
        new (std::nothrow) std::atomic<bool>(false));
    if (!intentional_close || !disconnect_notified) {
        ESP_LOGE(TAG, "Failed to allocate websocket connection state");
        socket.reset();
        return false;
    }
    {
        std::shared_ptr<std::atomic<bool>> retired;
        {
            std::lock_guard<std::mutex> lock(hello_mutex_);
            retired = std::move(intentional_close_);
            intentional_close_ = intentional_close;
        }
        // Destroy the retired flag outside hello_mutex_: its last
        // reference may be released here, and callbacks that still
        // hold it take hello_mutex_ on disconnect.
        retired.reset();
    }
    ExchangeSocket(socket);

    if (!token.empty()) {
        // If token not has a space, add "Bearer " prefix
        if (token.find(" ") == std::string::npos) {
            token = "Bearer " + token;
        }
        socket->SetHeader("Authorization", token.c_str());
    }
    socket->SetHeader("Protocol-Version", std::to_string(version_.load()).c_str());
    socket->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
    socket->SetHeader("Client-Id", Board::GetInstance().GetUuid().c_str());
#if CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
    const int vad = ConversationAudio::Get().vad_mode;
    socket->SetHeader("X-StackChan-VAD", vad == 0 ? "low" : vad == 2 ? "high" : "default");
    ESP_LOGI(TAG, "[CONV_AUDIO] Gemini VAD requested=%d", vad);
#endif
    // Supply cached context before the server discovers MCP tools and opens
    // Gemini Live. The handshake is shared by conversation and
    // standalone speech; never make a network request on this transport path.
    // Wake-reply preparation is a fixed utterance, not a conversation.
    if (!wake_reply && stackchan_ws_environment_context &&
        !Application::GetInstance().IsSleepTalkAnnouncementPending()) {
        constexpr size_t kContextCapacity = 1200;
        char* encoded_context = static_cast<char*>(heap_caps_calloc(
            kContextCapacity, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (encoded_context) {
            if (stackchan_ws_environment_context(encoded_context, kContextCapacity)) {
                socket->SetHeader("X-StackChan-Environment", encoded_context);
                ESP_LOGI(TAG, "[ENV] context header attached");
            }
            heap_caps_free(encoded_context);
        }
    }
    // Context is evaluated afresh for every WebSocket connection (normal
    // conversation and each standalone speech event share this path).
    if (!wake_reply && stackchan_wake_groggy_active && stackchan_wake_groggy_active()) {
        socket->SetHeader("X-StackChan-Wake-Groggy", "1");
        ESP_LOGI(TAG, "[SPEECH] wake_groggy=1");
    }
    log_connect_memory("headers_ready");

    socket->OnData([this, generation, intentional_close, disconnect_notified, connection_started_us, first_frame = true](const char* data, size_t len, bool binary) mutable {
        if (generation != websocket_generation_.load()) return;
        if (first_frame) {
            first_frame = false;
#if CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
            // The pinned esp-ml307 transport creates tcp_receive at priority 1.
            // Raise only this board's actual TCP receive task (not modem/other
            // transports). Match the Opus worker; input and application remain above it.
            if (std::strcmp(pcTaskGetName(nullptr), "tcp_receive") == 0 &&
                uxTaskPriorityGet(nullptr) < 5) {
                vTaskPrioritySet(nullptr, 5);
                ESP_LOGI(TAG, "[WS_RX_DIAG] tcp_receive priority=5");
            }
#endif
            ESP_LOGI(TAG, "[WS_RX_DIAG] first_frame elapsed_ms=%lu bytes=%u binary=%u internal=%u largest=%u",
                     (unsigned long)((esp_timer_get_time() - connection_started_us) / 1000),
                     (unsigned)len, (unsigned)binary,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
            ESP_LOGI(TAG, "[WS_RX_DIAG] receive_task=%s stack_free=%u",
                     pcTaskGetName(nullptr), (unsigned)uxTaskGetStackHighWaterMark(nullptr));
#endif
        }
        if (binary) {
            if (ready_generation_.load() != generation) return;
            if (on_incoming_audio_ != nullptr) {
                // Validate the framing before constructing a PCM/Opus packet.
                // A truncated WebSocket frame must never read beyond 'len'.
                const uint8_t* payload = reinterpret_cast<const uint8_t*>(data);
                size_t payload_length = len;
                uint32_t timestamp = 0;
                if (version_ == 2) {
                    if (len < sizeof(BinaryProtocol2)) {
                        ESP_LOGW(TAG, "Truncated protocol-v2 audio header: %u bytes", (unsigned)len);
                        return;
                    }
                    const auto* header = reinterpret_cast<const BinaryProtocol2*>(data);
                    payload_length = ntohl(header->payload_size);
                    if (payload_length > len - sizeof(BinaryProtocol2)) {
                        ESP_LOGW(TAG, "Invalid protocol-v2 audio payload length");
                        return;
                    }
                    payload = header->payload;
                    timestamp = ntohl(header->timestamp);
                } else if (version_ == 3) {
                    if (len < sizeof(BinaryProtocol3)) {
                        ESP_LOGW(TAG, "Truncated protocol-v3 audio header: %u bytes", (unsigned)len);
                        return;
                    }
                    const auto* header = reinterpret_cast<const BinaryProtocol3*>(data);
                    payload_length = ntohs(header->payload_size);
                    if (payload_length > len - sizeof(BinaryProtocol3)) {
                        ESP_LOGW(TAG, "Invalid protocol-v3 audio payload length");
                        return;
                    }
                    payload = header->payload;
                }
                on_incoming_audio_(std::make_unique<AudioStreamPacket>(AudioStreamPacket{
                    .sample_rate = server_sample_rate_,
                    .frame_duration = server_frame_duration_,
                    .timestamp = timestamp,
                    .payload = std::vector<uint8_t>(payload, payload + payload_length)}));
            }
        } else {
            // Parse JSON data
            auto root = cJSON_ParseWithLength(data, len);
            auto type = cJSON_GetObjectItem(root, "type");
            if (cJSON_IsString(type)) {
                if (strcmp(type->valuestring, "hello") == 0) {
                    if (!intentional_close->load() && !disconnect_notified->load()) {
                        ParseServerHello(root, generation);
                    }
                } else if (strcmp(type->valuestring, "session") == 0) {
                    // Only the explicit server idle timeout is a normal end
                    // of conversation. Provider and network failures still
                    // trigger automatic reconnect.
                    auto reason = cJSON_GetObjectItem(root, "reason");
                    if (cJSON_IsString(reason) &&
                        strcmp(reason->valuestring, "idle") == 0 &&
                        generation == websocket_generation_.load()) {
                        intentional_close->store(true);
                        ESP_LOGI(TAG, "Server ended idle session; returning to wake-word standby");
                    }
                } else {
                    if (ready_generation_.load() == generation && on_incoming_json_ != nullptr) {
                        callback_generation_.store(generation, std::memory_order_relaxed);
                        on_incoming_json_(root);
                    }
                }
            } else {
                ESP_LOGE(TAG, "Missing message type, data: %s", std::string(data, len).c_str());
            }
            cJSON_Delete(root);
        }
        MarkIncoming();
    });

    // Callbacks run on the transport's receive task, which on 4G modems is the
    // AT event task and cannot send, so the Pong is sent from the main task.
    std::weak_ptr<WebSocket> weak_websocket = socket;
    socket->OnPing([weak_websocket](const char* data, size_t len) {
        Application::GetInstance().Schedule([weak_websocket, payload = std::string(data, len)]() {
            if (auto websocket = weak_websocket.lock()) {
                websocket->SendPong(payload.data(), payload.size());
            }
        });
    });

    socket->OnDisconnected([this, generation, intentional_close, disconnect_notified]() {
        if (generation != websocket_generation_.load() || disconnect_notified->exchange(true)) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(hello_mutex_);
            if (generation != websocket_generation_.load()) return;
            unsigned expected = generation;
            if (!ready_generation_.compare_exchange_strong(expected, 0)) {
                // Early TCP loss also wakes the in-progress hello wait.
                xEventGroupSetBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT);
            }
        }
        const bool unexpected = !intentional_close->load();
        ESP_LOGI(TAG, "Websocket disconnected (%s)", unexpected ? "unexpected" : "requested");
        callback_generation_.store(generation, std::memory_order_relaxed);
        // Notify unexpected loss first; Application snapshots its active state
        // before the regular close callback transitions it back to idle.
        if (unexpected && on_disconnected_ != nullptr) {
            on_disconnected_();
        }
        if (on_audio_channel_closed_ != nullptr) {
            on_audio_channel_closed_();
        }
    });

    ESP_LOGI(TAG, "Connecting to websocket server: %s with version: %d", url.c_str(), version_.load());
    if (cancel && cancel->load()) {
        socket.reset();
        DiscardFailedAttempt(generation);
        return false;
    }
    if (auto connected = socket->Connect(url.c_str()); !connected) {
        log_connect_memory("connect_failed");
        LogSocketUsage("connect_failed");
        ESP_LOGE(TAG, "Failed to connect to websocket server: %s",
                 connected.error().ToString().c_str());
        if (report_errors && !(cancel && cancel->load())) {
            SetError(Lang::Strings::SERVER_NOT_CONNECTED, url);
        }
        socket.reset();
        DiscardFailedAttempt(generation);
        return false;
    }

    log_connect_memory("websocket_connected");
    LogSocketUsage("websocket_connected");

    // Send hello message to describe the client
    if (cancel && cancel->load()) {
        socket.reset();
        DiscardFailedAttempt(generation);
        return false;
    }
    auto message = GetHelloMessage();
    const int64_t hello_send_started_us = esp_timer_get_time();
    if (message.empty() || !SendText(message)) {
        ESP_LOGE(TAG, "Failed to create or send websocket hello");
        log_connect_memory("hello_send_failed");
        socket.reset();
        DiscardFailedAttempt(generation);
        return false;
    }
    ESP_LOGI(TAG, "[WS_TX_DIAG] hello bytes=%u send_us=%lu", (unsigned)message.size(),
             (unsigned long)(esp_timer_get_time() - hello_send_started_us));
    log_connect_memory("hello_sent");

    // Wait for server hello
    EventBits_t bits = 0;
    if (!cancel) {
        bits = xEventGroupWaitBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT,
                                  pdTRUE, pdFALSE, pdMS_TO_TICKS(15000));
    } else if (!wake_reply) {
        bits = xEventGroupWaitBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT |
                                  WEBSOCKET_PROTOCOL_CANCEL_OPEN_EVENT, pdTRUE, pdFALSE, pdMS_TO_TICKS(15000));
    } else {
        const int64_t deadline = esp_timer_get_time() + 15000000LL;
        while (!cancel->load() && esp_timer_get_time() < deadline) {
            bits = xEventGroupWaitBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT,
                                       pdTRUE, pdFALSE, pdMS_TO_TICKS(50) + 1);
            if (bits & WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT) break;
        }
    }
    if (cancel && cancel->load()) {
        socket.reset();
        DiscardFailedAttempt(generation);
        return false;
    }
    log_connect_memory((bits & WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT) ? "hello_received" : "hello_timeout");
    if (!(bits & WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT) || !IsAudioChannelOpened()) {
        LogSocketUsage("hello_timeout");
        ESP_LOGE(TAG, "Failed to receive server hello");
        if (report_errors && !(cancel && cancel->load())) {
            SetError(Lang::Strings::SERVER_TIMEOUT);
        }
        socket.reset();
        DiscardFailedAttempt(generation);
        return false;
    }

    report_connect_errors_ = true;
    if (on_audio_channel_opened_ != nullptr) {
        callback_generation_.store(generation, std::memory_order_relaxed);
        on_audio_channel_opened_();
    }

    return true;
}

std::string WebsocketProtocol::GetHelloMessage() {
    // keys: message type, version, audio_params (format, sample_rate, channels)
    cJSON* root = cJSON_CreateObject();
    if (!root) return {};
    if (!cJSON_AddStringToObject(root, "type", "hello") ||
        !cJSON_AddNumberToObject(root, "version", version_.load())) {
        cJSON_Delete(root);
        return {};
    }
    cJSON* features = cJSON_CreateObject();
    if (!features) {
        cJSON_Delete(root);
        return {};
    }
#if CONFIG_USE_SERVER_AEC
    if (!cJSON_AddBoolToObject(features, "aec", true)) {
        cJSON_Delete(features);
        cJSON_Delete(root);
        return {};
    }
#endif
    if (!cJSON_AddBoolToObject(features, "mcp", true) ||
        !cJSON_AddItemToObject(root, "features", features)) {
        cJSON_Delete(features);
        cJSON_Delete(root);
        return {};
    }
    AddTextFontCapabilities(root);
    if (!cJSON_AddStringToObject(root, "transport", "websocket")) {
        cJSON_Delete(root);
        return {};
    }
    cJSON* audio_params = cJSON_CreateObject();
    if (!audio_params || !cJSON_AddStringToObject(audio_params, "format", "opus") ||
        !cJSON_AddNumberToObject(audio_params, "sample_rate", 16000) ||
        !cJSON_AddNumberToObject(audio_params, "channels", 1) ||
        !cJSON_AddNumberToObject(audio_params, "frame_duration", OPUS_FRAME_DURATION_MS) ||
        !cJSON_AddItemToObject(root, "audio_params", audio_params)) {
        cJSON_Delete(audio_params);
        cJSON_Delete(root);
        return {};
    }
    auto json_str = cJSON_PrintUnformatted(root);
    std::string message;
    if (json_str) {
        message.assign(json_str);
        cJSON_free(json_str);
    }
    cJSON_Delete(root);
    return message;
}

void WebsocketProtocol::DiscardFailedAttempt(unsigned generation) {
    {
        std::lock_guard<std::mutex> lock(hello_mutex_);
        if (websocket_generation_.load() != generation) return;
        websocket_generation_.fetch_add(1);
        ready_generation_.store(0);
        xEventGroupClearBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT);
    }
    CloseAudioChannel(false);
}

void WebsocketProtocol::ParseServerHello(const cJSON* root, unsigned generation) {
    std::lock_guard<std::mutex> lock(hello_mutex_);
    if (websocket_generation_.load() != generation || ready_generation_.load() == generation ||
        !intentional_close_ || intentional_close_->load()) {
        return;
    }
    auto transport = cJSON_GetObjectItem(root, "transport");
    if (!cJSON_IsString(transport)) {
        ESP_LOGE(TAG, "Missing or non-string transport in server hello");
        return;
    }
    if (strcmp(transport->valuestring, "websocket") != 0) {
        ESP_LOGE(TAG, "Unsupported transport: %s", transport->valuestring);
        return;
    }

    int sample_rate = server_sample_rate_;
    int frame_duration = server_frame_duration_;
    auto audio_params = cJSON_GetObjectItem(root, "audio_params");
    if (audio_params != nullptr) {
        if (!cJSON_IsObject(audio_params)) return;
        auto rate = cJSON_GetObjectItem(audio_params, "sample_rate");
        auto duration = cJSON_GetObjectItem(audio_params, "frame_duration");
        if ((rate && (!cJSON_IsNumber(rate) || rate->valuedouble != rate->valueint)) ||
            (duration && (!cJSON_IsNumber(duration) || duration->valuedouble != duration->valueint))) {
            ESP_LOGW(TAG, "Ignoring invalid server hello audio format");
            return;
        }
        if (rate) sample_rate = rate->valueint;
        if (duration) frame_duration = duration->valueint;
    }
    if (!IsOpusDecodeFormatSupported(sample_rate, frame_duration)) {
        ESP_LOGW(TAG, "Ignoring unsupported server audio format %d Hz / %d ms", sample_rate, frame_duration);
        return;
    }

    auto session_id = cJSON_GetObjectItem(root, "session_id");
    if (cJSON_IsString(session_id)) {
        session_id_ = session_id->valuestring;
        ESP_LOGI(TAG, "Session ID: %s", session_id_.c_str());
    }
    server_sample_rate_ = sample_rate;
    server_frame_duration_ = frame_duration;
    ready_generation_.store(generation);
    xEventGroupSetBits(event_group_handle_, WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT);
}

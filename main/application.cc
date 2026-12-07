#include "application.h"
#include "audio/contention_trace.h"
#include <hal/hal.h>
#include "assets.h"
#include "assets/lang_config.h"
#include "audio_codec.h"
#include "board.h"
#include "cjson_utils.h"
#include "display.h"
#include "mcp_server.h"
#include "mqtt_protocol.h"
#include "settings.h"
#include "system_info.h"
#include "text_glyph_payload.h"
#include "websocket_protocol.h"
#include <esp_app_desc.h>
#if CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
#include <stackchan/config/server_boot_policy.h>
#endif

#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_heap_caps.h>
#include <arpa/inet.h>
#include <cJSON.h>
#include <algorithm>
#include <cstring>
#include <limits>

#define TAG "Application"

extern "C" bool stackchan_wake_reply_prepare_allowed() __attribute__((weak));
extern "C" bool stackchan_wake_reply_manual_prepare_allowed() __attribute__((weak));
extern "C" bool stackchan_wake_reply_play_allowed() __attribute__((weak));
extern "C" uint32_t stackchan_audio_event_begin(uint16_t, uint32_t, uint32_t) __attribute__((weak));
extern "C" bool stackchan_audio_event_acquire(uint16_t, uint32_t, uint32_t) __attribute__((weak));
extern "C" bool stackchan_audio_event_holds(uint16_t, uint32_t, uint32_t) __attribute__((weak));
extern "C" void stackchan_audio_event_finish(uint16_t, uint32_t, bool, uint8_t) __attribute__((weak));

namespace {
// StackChan uses the wake word to enter a conversation, not to interrupt
// one that is already listening or speaking. Standalone speech still accepts
// the existing wake-word handoff. Realtime microphone/AEC is independent.
bool SuppressConversationWakeWord(DeviceState state, bool standalone) {
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
    return !standalone && (state == kDeviceStateListening || state == kDeviceStateSpeaking);
#else
    (void)state;
    (void)standalone;
    return false;
#endif
}
AudioActivityToken BeginActivity(AudioActivityType type, uint32_t mask = 0, AudioActivityToken parent = {}) {
    const auto id = static_cast<uint16_t>(type);
    return {id, stackchan_audio_event_begin ? stackchan_audio_event_begin(id, parent.generation, mask) : UINT32_MAX, true};
}
bool AcquireActivity(AudioActivityToken token, uint32_t mask) {
    return token && (!stackchan_audio_event_acquire || stackchan_audio_event_acquire(token.type, token.generation, mask));
}
void FinishActivity(AudioActivityToken token, AudioActivityResult result) {
    if (token && stackchan_audio_event_finish)
        stackchan_audio_event_finish(token.type, token.generation, token.external, static_cast<uint8_t>(result));
}
} // namespace

bool Application::BeginConversationActivity() {
    if (!conversation_activity_) {
        conversation_activity_ = BeginActivity(AudioActivityType::Conversation);
        conversation_result_ = AudioActivityResult::Completed;
    }
    return static_cast<bool>(conversation_activity_);
}
void Application::EndConversationActivity(AudioActivityResult result) {
    FinishActivity(conversation_activity_, result);
    conversation_activity_ = {};
}

// Diagnostic-only: internal heap, largest contiguous allocation and PSRAM.
static void LogMemorySnapshot(const char* stage) {
    ESP_LOGI(TAG, "[MEM_DIAG] %s internal=%u largest=%u min_internal=%u psram=%u",
             stage,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
}

Application::Application() : notify_player_(audio_service_) {
    event_group_ = xEventGroupCreate();

#if CONFIG_USE_DEVICE_AEC && CONFIG_USE_SERVER_AEC
#error "CONFIG_USE_DEVICE_AEC and CONFIG_USE_SERVER_AEC cannot be enabled at the same time"
#elif CONFIG_USE_DEVICE_AEC
    aec_mode_ = kAecOnDeviceSide;
#elif CONFIG_USE_SERVER_AEC
    aec_mode_ = kAecOnServerSide;
#else
    aec_mode_ = kAecOff;
#endif

    esp_timer_create_args_t clock_timer_args = {.callback =
                                                    [](void* arg) {
                                                        Application* app = (Application*)arg;
                                                        xEventGroupSetBits(app->event_group_,
                                                                           MAIN_EVENT_CLOCK_TICK);
                                                    },
                                                .arg = this,
                                                .dispatch_method = ESP_TIMER_TASK,
                                                .name = "clock_timer",
                                                .skip_unhandled_events = true};
    esp_timer_create(&clock_timer_args, &clock_timer_handle_);
}

Application::~Application() {
    notify_player_.Stop();
    if (clock_timer_handle_ != nullptr) {
        esp_timer_stop(clock_timer_handle_);
        esp_timer_delete(clock_timer_handle_);
    }
    if (startup_wake_word_hint_timer_ != nullptr) {
        esp_timer_stop(startup_wake_word_hint_timer_);
        esp_timer_delete(startup_wake_word_hint_timer_);
    }
    vEventGroupDelete(event_group_);
}

bool Application::SetDeviceState(DeviceState state) {
    return SetDeviceStateInternal(state, false);
}

bool Application::SetDeviceStateInternal(DeviceState state, bool local_reply_handoff) {
    // A text-only WebSocket announcement goes directly from CONNECTING to
    // SPEAKING. Permit that one transition without entering LISTENING or
    // enabling the microphone; ordinary conversations retain strict rules.
    const bool standalone_speech =
        state == kDeviceStateSpeaking && IsAnnouncementActive();
    const auto previous = GetDeviceState();
    const bool announcement = IsAnnouncementActive();
    // The existing state machine remains the authority on legal transitions.
    const bool conversation = !announcement && previous != state &&
        (state == kDeviceStateConnecting || state == kDeviceStateListening || state == kDeviceStateSpeaking);
    const bool new_conversation = conversation && !conversation_activity_;
    if (conversation && (!BeginConversationActivity() || !AcquireActivity(conversation_activity_, kActivityConversation))) {
        if (new_conversation) EndConversationActivity(AudioActivityResult::Failed);
        return false;
    }
    if (!state_machine_.TransitionTo(state, standalone_speech, local_reply_handoff)) {
        if (new_conversation) EndConversationActivity(AudioActivityResult::Failed);
        return false;
    }
    if (previous != state) {
        std::lock_guard<std::mutex> lock(conversation_remark_mutex_);
        if (!announcement && (state == kDeviceStateConnecting ||
                              (state == kDeviceStateListening && previous == kDeviceStateIdle))) {
            conversation_remark_.Clear();
        } else if (state == kDeviceStateIdle) {
            conversation_remark_.OnIdle(esp_timer_get_time() / 1000, 45000 + esp_random() % 30001);
        }
    }
    return true;
}

void Application::ClearConversationRemark() {
    std::lock_guard<std::mutex> lock(conversation_remark_mutex_);
    conversation_remark_.Clear();
}

std::string Application::TakeDueConversationRemark(bool eligible, bool quiet) {
    std::lock_guard<std::mutex> lock(conversation_remark_mutex_);
    return conversation_remark_.Take(esp_timer_get_time() / 1000,
        eligible && GetDeviceState() == kDeviceStateIdle && !IsAnnouncementActive() &&
        !wake_word_handoff_pending_.load(), quiet);
}

void Application::Initialize() {
    auto& board = Board::GetInstance();
    SetDeviceState(kDeviceStateStarting);

    // Setup the display
    auto display = board.GetDisplay();
    display->SetupUI();
    // Print board name/version info
    display->SetChatMessage("system", SystemInfo::GetUserAgent().c_str());

    // Setup the audio service
    LogMemorySnapshot("before_audio_init");
    auto codec = board.GetAudioCodec();
    audio_service_.Initialize(codec);
    LogMemorySnapshot("after_audio_init");
    if (!audio_service_.Start()) {
        SetLastErrorMessage("Audio service startup failed");
        xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
    }
    LogMemorySnapshot("after_audio_tasks");
    ESP_LOGI(TAG, "After board/audio init");
    SystemInfo::PrintHeapStats();

    AudioServiceCallbacks callbacks;
    callbacks.on_send_queue_available = [this]() {
        xEventGroupSetBits(event_group_, MAIN_EVENT_SEND_AUDIO);
    };
    callbacks.on_wake_word_detected = [this](const std::string& wake_word) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_WAKE_WORD_DETECTED);
    };
    callbacks.on_vad_change = [this](bool speaking) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_VAD_CHANGE);
    };
    callbacks.on_playback_drained = [this]() {
        xEventGroupSetBits(event_group_, MAIN_EVENT_PLAYBACK_DRAINED);
    };
    callbacks.on_playback_progress = [this](uint32_t playback_id, uint32_t media_position_ms) {
        notify_player_.OnPlaybackProgress(playback_id, media_position_ms);
    };
    callbacks.on_speech_playback_progress = [this](uint32_t generation, uint32_t played_ms) {
        if (GetDeviceState() != kDeviceStateSpeaking) return;
        SchedulePlaybackProgress(generation, played_ms);
    };
    callbacks.on_speech_phrase_boundary = [this](uint32_t generation, uint32_t played_ms) {
        if (GetDeviceState() != kDeviceStateSpeaking) return;
        Schedule([this, generation, played_ms]() {
            if (GetDeviceState() != kDeviceStateSpeaking ||
                audio_service_.PlaybackGeneration() != generation) return;
            const auto elapsed = std::to_string(played_ms);
            Board::GetInstance().GetDisplay()->SetChatMessage("assistant_pause", elapsed.c_str());
        });
    };
    audio_service_.SetCallbacks(callbacks);

    // Add state change listeners
    state_machine_.AddStateChangeListener([this](DeviceState old_state, DeviceState new_state) {
        xEventGroupSetBits(event_group_, MAIN_EVENT_STATE_CHANGED);
        const bool conversation_state = old_state == kDeviceStateConnecting ||
                                        old_state == kDeviceStateListening ||
                                        old_state == kDeviceStateSpeaking;
        if (conversation_state && new_state == kDeviceStateIdle) {
            Board::GetInstance().OnConversationEnded();
        }
    });

    // Start the clock timer to update the status bar
    esp_timer_start_periodic(clock_timer_handle_, 1000000);

    // Add MCP common tools (only once during initialization)
    auto& mcp_server = McpServer::GetInstance();
    mcp_server.AddCommonTools();
    mcp_server.AddUserOnlyTools();
    // Registration is complete here, so this is the only place the whole inventory exists.
    // It is logged because a server that accepts a bounded number of tools drops the rest
    // quietly: the only sign on this device was an alert at boot and a sad face, which is
    // easy to see and hard to connect to a tool list.
    mcp_server.LogToolInventory();

    // Set network event callback for UI updates and network state handling
    board.SetNetworkEventCallback([this](NetworkEvent event, const std::string& data) {
        auto display = Board::GetInstance().GetDisplay();

        switch (event) {
            case NetworkEvent::Scanning:
                display->ShowNotification(Lang::Strings::SCANNING_WIFI, 30000);
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_DISCONNECTED);
                break;
            case NetworkEvent::Connecting: {
                if (data.empty()) {
                    // Cellular network - registering without carrier info yet
                    display->SetStatus(Lang::Strings::REGISTERING_NETWORK);
                } else {
                    // WiFi or cellular with carrier info
                    std::string msg = Lang::Strings::CONNECT_TO;
                    msg += data;
                    msg += "...";
                    display->ShowNotification(msg.c_str(), 30000);
                }
                break;
            }
            case NetworkEvent::Connected: {
                std::string msg = Lang::Strings::CONNECTED_TO;
                msg += data;
                display->ShowNotification(msg.c_str(), 30000);
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_CONNECTED);
                break;
            }
            case NetworkEvent::Disconnected:
                xEventGroupSetBits(event_group_, MAIN_EVENT_NETWORK_DISCONNECTED);
                break;
            case NetworkEvent::WifiConfigModeEnter:
                // WiFi config mode enter is handled by WifiBoard internally
                break;
            case NetworkEvent::WifiConfigModeExit:
                // WiFi config mode exit is handled by WifiBoard internally
                break;
            // Cellular modem specific events
            case NetworkEvent::ModemDetecting:
                display->SetStatus(Lang::Strings::DETECTING_MODULE);
                break;
            case NetworkEvent::ModemErrorNoSim:
                Alert(Lang::Strings::ERROR, Lang::Strings::PIN_ERROR, "warning",
                      Lang::Sounds::OGG_ERR_PIN);
                break;
            case NetworkEvent::ModemErrorRegDenied:
                Alert(Lang::Strings::ERROR, Lang::Strings::REG_ERROR, "warning",
                      Lang::Sounds::OGG_ERR_REG);
                break;
            case NetworkEvent::ModemErrorInitFailed:
                Alert(Lang::Strings::ERROR, Lang::Strings::MODEM_INIT_ERROR, "warning",
                      Lang::Sounds::OGG_EXCLAMATION);
                break;
            case NetworkEvent::ModemErrorTimeout:
                display->SetStatus(Lang::Strings::REGISTERING_NETWORK);
                break;
        }
    });

    // Start network asynchronously
    board.StartNetwork();

    // Update the status bar immediately to show the network state
    display->UpdateStatusBar(true);
}

void Application::Run() {
    // Set the priority of the main task to 10
    vTaskPrioritySet(nullptr, 10);

    const EventBits_t ALL_EVENTS =
        MAIN_EVENT_SCHEDULE | MAIN_EVENT_SEND_AUDIO | MAIN_EVENT_WAKE_WORD_DETECTED |
        MAIN_EVENT_VAD_CHANGE | MAIN_EVENT_CLOCK_TICK | MAIN_EVENT_ERROR |
        MAIN_EVENT_NETWORK_CONNECTED | MAIN_EVENT_NETWORK_DISCONNECTED | MAIN_EVENT_TOGGLE_CHAT |
        MAIN_EVENT_START_LISTENING | MAIN_EVENT_STOP_LISTENING | MAIN_EVENT_ACTIVATION_DONE |
        MAIN_EVENT_STATE_CHANGED | MAIN_EVENT_PLAYBACK_DRAINED | MAIN_EVENT_STARTUP_HINT_TIMEOUT |
        MAIN_EVENT_AUDIO_CHANNEL_CLOSED | MAIN_EVENT_WAKE_REPLY_READY | MAIN_EVENT_CONNECTION_DONE;

    while (true) {
        auto bits = xEventGroupWaitBits(event_group_, ALL_EVENTS, pdTRUE, pdFALSE, portMAX_DELAY);

        if (bits & MAIN_EVENT_ERROR) {
            conversation_result_ = AudioActivityResult::Failed;
            if (playback_queue_overflow_.exchange(false)) {
                ClearPendingTtsAudio();
                audio_service_.ResetDecoder();
                if (protocol_ && !IsAnnouncementActive()) CloseAudioChannel(false);
            }
            if (IsAnnouncementActive()) FinishAnnouncement("network_error");
            if (GetDeviceState() == kDeviceStateNotifying) {
                StopNotification();
            }
            SetDeviceState(kDeviceStateIdle);
            const std::string error = LastErrorMessage();
            Alert(Lang::Strings::ERROR, error.c_str(), "cancel", Lang::Sounds::OGG_EXCLAMATION);
        }

        if (bits & MAIN_EVENT_NETWORK_CONNECTED) {
            HandleNetworkConnectedEvent();
        }

        if (bits & MAIN_EVENT_NETWORK_DISCONNECTED) {
            HandleNetworkDisconnectedEvent();
        }

        if (bits & MAIN_EVENT_ACTIVATION_DONE) {
            HandleActivationDoneEvent();
        }

        if (bits & MAIN_EVENT_STATE_CHANGED) {
            HandleStateChangedEvent();
        }

        if (bits & MAIN_EVENT_PLAYBACK_DRAINED) {
            if (audio_service_.IsPlaybackIdle()) {
                notify_player_.OnPlaybackDrained();
                // TTS stop can arrive before decoded PCM has finished playing.
                // Do not enter listening mode early: otherwise playback ticks
                // stop and StackChan treats all remaining text as a review.
                if (tts_stop_pending_ && GetDeviceState() == kDeviceStateSpeaking) {
                    tts_stop_pending_ = false;
                    ESP_LOGI(TAG, "TTS playback drained; leaving speaking state");
                    if (IsAnnouncementActive()) FinishAnnouncement();
                    else FinishConversationPlayback();
                }
            }
            // Deferred listening start (auto mode): the playback queue has
            // drained, so it is now safe to enable voice processing.
            if (pending_listening_start_ && GetDeviceState() == kDeviceStateListening &&
                audio_service_.IsPlaybackIdle()) {
                pending_listening_start_ = false;
                StartListeningAudio();
            }
        }

        if (bits & MAIN_EVENT_TOGGLE_CHAT) {
            HandleToggleChatEvent();
        }

        if (bits & MAIN_EVENT_START_LISTENING) {
            HandleStartListeningEvent();
        }

        if (bits & MAIN_EVENT_STOP_LISTENING) {
            HandleStopListeningEvent();
        }

        if (bits & MAIN_EVENT_SEND_AUDIO) {
            // Bound a backlog's work per dispatch, without changing packet order
            // or the normal one-packet realtime path. A synchronous individual
            // send may still block; the connection policy remains unchanged.
            constexpr unsigned kSendBatch = 8;
            constexpr int64_t kSendBudgetUs = 10000;
            const int64_t begin = esp_timer_get_time();
            for (unsigned i = 0; i < kSendBatch; ++i) {
                auto packet = audio_service_.PopPacketFromSendQueue();
                if (!packet) break;
                const bool sent = !protocol_ || stackchan::contention::MeasureSend(packet->payload.size(), [&] {
                    return protocol_->SendAudioRetained(packet);
                });
                audio_service_.RecycleSendPacket(std::move(packet));
                if (!sent) {
                    // Discard stale realtime audio on a failed send as before.
                    audio_service_.DiscardSendQueue();
                    break;
                }
                if (esp_timer_get_time() - begin >= kSendBudgetUs) break;
            }
            // The producer also signals after publishing a packet. Checking
            // under the queue mutex prevents a leftover backlog losing its wake.
            if (audio_service_.HasPendingSendPackets())
                xEventGroupSetBits(event_group_, MAIN_EVENT_SEND_AUDIO);
        }

        if (bits & MAIN_EVENT_WAKE_WORD_DETECTED) {
            HandleWakeWordDetectedEvent();
        }

        if (bits & MAIN_EVENT_VAD_CHANGE) {
            if (GetDeviceState() == kDeviceStateListening) {
                auto led = Board::GetInstance().GetLed();
                led->OnStateChanged();
            }
        }

        if (bits & MAIN_EVENT_SCHEDULE) {
            // Keep this snapshot FIFO intact: TTS start, subtitles, phrase
            // boundaries and stop must not be reordered across dispatches.
            std::deque<MainTask> tasks;
            std::unique_lock<std::mutex> lock(mutex_);
            tasks.swap(main_tasks_);
            lock.unlock();
            for (auto& task : tasks) {
                if (task.playback_progress) {
                    if (GetDeviceState() == kDeviceStateSpeaking &&
                        audio_service_.PlaybackGeneration() == task.generation) {
                        const auto elapsed = std::to_string(task.played_ms);
                        Board::GetInstance().GetDisplay()->SetChatMessage("assistant_tick", elapsed.c_str());
                    }
                } else {
                    task.callback();
                }
            }
        }

        if (bits & MAIN_EVENT_AUDIO_CHANNEL_CLOSED) {
            HandleAudioChannelClosedEvent();
        }
        if (bits & MAIN_EVENT_CONNECTION_DONE) HandleConnectionDone();

        if (bits & MAIN_EVENT_CLOCK_TICK) {
            if (network_.ActivationRetryPending() && network_.Connected()) {
                HandleNetworkConnectedEvent();
            }
            clock_ticks_++;
            auto display = Board::GetInstance().GetDisplay();
            display->UpdateStatusBar();
            TryStartLocalNetworkService();
            MaybeReconnectAudioChannel();
            // A wake word can interrupt standalone speech already playing through
            // the single audio decoder. Cancel and fully close that socket
            // BEFORE starting the wake-word greeting on a new Live turn.
            if (!pending_wake_word_greeting_.empty()) {
                if (!connection_attempt_.Busy() && !IsAnnouncementActive() && GetDeviceState() == kDeviceStateIdle &&
                    (!protocol_ || !AudioChannelReady()) &&
                    audio_service_.IsPlaybackIdle() &&
                    RequestAnnouncement(pending_wake_word_greeting_kind_, pending_wake_word_greeting_.c_str())) {
                    ESP_LOGI(TAG, "[SPEECH] kind=%s phase=queued_after_interruption", pending_wake_word_greeting_kind_);
                    pending_wake_word_greeting_.clear();
                    pending_wake_word_since_us_ = 0;
                } else if (pending_wake_word_since_us_ &&
                           esp_timer_get_time() - pending_wake_word_since_us_ > 15000000) {
                    ESP_LOGW(TAG, "[SPEECH] kind=wake_word phase=greeting_retry_timeout");
                    pending_wake_word_greeting_.clear();
                    pending_wake_word_since_us_ = 0;
                    // Do not interrupt another user's conversation. The
                    // original wake-word path resumes when genuinely idle.
                }
            }
            // Voice-first wake follows the regular listening path only after
            // the announcement has ended AND its socket is fully closed.
            if (pending_wake_word_greeting_.empty() &&
                wake_word_handoff_pending_ && !IsAnnouncementActive()) {
                if (!connection_attempt_.Busy() && GetDeviceState() == kDeviceStateIdle &&
                    (!protocol_ || !AudioChannelReady()) &&
                    audio_service_.IsPlaybackIdle()) {
                    std::string word = std::move(wake_word_after_announcement_);
                    wake_word_after_announcement_.clear();
                    ESP_LOGI(TAG, "[SPEECH] kind=wake_word phase=handoff_to_listening");
                    BeginWakeWordInvoke(word);
                    wake_word_handoff_pending_ = false;
                } else if (GetDeviceState() == kDeviceStateListening ||
                           GetDeviceState() == kDeviceStateSpeaking) {
                    // User initiated another dialogue; do not replay the
                    // already-consumed wake word after that dialogue ends.
                    wake_word_after_announcement_.clear();
                    wake_word_handoff_pending_ = false;
                }
            }
            // A failed standalone request must not hold wake-up indefinitely.
            const auto speech = speech_event_.Current();
            if (speech.id && esp_timer_get_time() - speech.accepted_us > 75000000) {
                FinishAnnouncement("timeout", speech.id);
            }

            if (GetDeviceState() == kDeviceStateSpeaking) ReportTtsDiagnostics("stall");

            // Keep memory-low-watermark diagnostics without repeating identical
            // healthy heap reports every ten seconds on the StackChan console.
            if (clock_ticks_ % 10 == 0) {
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
                static size_t last_reported_min = std::numeric_limits<size_t>::max();
                const size_t minimum = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
                if (minimum < last_reported_min) {
                    last_reported_min = minimum;
                    SystemInfo::PrintHeapStats();
                }
#else
                SystemInfo::PrintHeapStats();
#endif
            }
        }
        if (bits & MAIN_EVENT_STARTUP_HINT_TIMEOUT) {
            HideStartupWakeWordHint();
        }
        ShowStartupWakeWordHint();
        if (bits & (MAIN_EVENT_WAKE_REPLY_READY | MAIN_EVENT_CLOCK_TICK)) ResumeWakeReplyDeferred();
        // Save requests are dispatched immediately on the application owner.
        // The same admission gate also retries pending requests when idle.
        if (bits & (MAIN_EVENT_CLOCK_TICK | MAIN_EVENT_WAKE_REPLY_READY |
                    MAIN_EVENT_STATE_CHANGED | MAIN_EVENT_AUDIO_CHANNEL_CLOSED))
            TickWakeReplyPreparation();
    }
}

void Application::TryStartLocalNetworkService() {
    if (!network_.Connected() || !local_network_service_starter_ || IsAnnouncementActive()) return;
    const auto state = GetDeviceState();
    if (state != kDeviceStateStarting && state != kDeviceStateWifiConfiguring &&
        state != kDeviceStateActivating && state != kDeviceStateIdle) return;

    // Do not delay activation when local service resources are unavailable.
    // The service owns its retry interval; never call it from the Wi-Fi event task.
    if (local_network_service_starter_()) local_network_service_starter_ = nullptr;
}

void Application::HandleNetworkConnectedEvent() {
    ESP_LOGI(TAG, "Network connected");
    network_.SetConnected(true);
    TryStartLocalNetworkService();
    auto state = GetDeviceState();

    if (state == kDeviceStateStarting || state == kDeviceStateWifiConfiguring ||
        (state == kDeviceStateActivating && network_.ActivationRetryPending())) {
        // Allocate the activation task or retry on the next clock tick.
        SetDeviceState(kDeviceStateActivating);
        if (activation_task_handle_ != nullptr) {
            ESP_LOGW(TAG, "Activation task already running");
            return;
        }

        const auto created = xTaskCreate(
            [](void* arg) {
                Application* app = static_cast<Application*>(arg);
                app->ActivationTask();
                app->activation_task_handle_ = nullptr;
                vTaskDelete(NULL);
            },
            "activation", 4096 * 2, this, 2, &activation_task_handle_);
        network_.SetActivationRetryPending(created != pdPASS);
        if (network_.ActivationRetryPending()) {
            activation_task_handle_ = nullptr;
            ESP_LOGE(TAG, "Activation task allocation failed; retrying on the next clock tick");
        }
    }

    // Update the status bar immediately to show the network state
    auto display = Board::GetInstance().GetDisplay();
    display->UpdateStatusBar(true);
}

void Application::HandleNetworkDisconnectedEvent() {
    conversation_result_ = AudioActivityResult::Failed;
    network_.SetConnected(false);
    wake_reply_cache_.Cancel();
    // An accepted speech event owns its cleanup even before opening a socket.
    if (IsAnnouncementActive()) FinishAnnouncement("network_disconnected");
    // Close current conversation when network disconnected
    auto state = GetDeviceState();
    if (state == kDeviceStateNotifying) {
        StopNotification();
    }
    if (state == kDeviceStateConnecting || state == kDeviceStateListening ||
        state == kDeviceStateSpeaking) {
        ESP_LOGI(TAG, "Closing audio channel due to network disconnection");
        CloseAudioChannel();
    }

    // Update the status bar immediately to show the network state
    auto display = Board::GetInstance().GetDisplay();
    display->UpdateStatusBar(true);
}

void Application::MaybeReconnectAudioChannel() {
    if (low_battery_mode_.load()) return;
    if (wake_reply_cache_.Busy()) {
        if (network_.ReconnectPending()) wake_reply_cache_.Cancel();
        return;
    }
    if (connection_attempt_.Busy() || !network_.ReconnectDue(esp_timer_get_time()) || !is_websocket_protocol_ || !protocol_ ||
        wake_word_handoff_pending_ || IsAnnouncementActive() ||
        GetDeviceState() != kDeviceStateIdle) {
        return;
    }

    // Only unexpected losses while a conversation was active arm this path.
    // Manual stop, wake-word invocation, and normal connection attempts retain
    // their existing behavior. Backoff retries do not play error sounds.
    if (!SetDeviceState(kDeviceStateConnecting)) {
        return;
    }
    Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    const unsigned attempt = network_.BeginAttempt();
    ESP_LOGI(TAG, "Automatically reconnecting WebSocket (attempt %u)", attempt);

    ConnectAudioChannel(true, [this](bool opened) {
        if (GetDeviceState() != kDeviceStateConnecting) return;
        if (opened) {
            network_.Reconnected();
            ESP_LOGI(TAG, "WebSocket reconnected; resuming microphone listening");
            SetListeningMode(listening_mode_);
            return;
        }
        Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
        conversation_result_ = AudioActivityResult::Failed;
        SetDeviceState(kDeviceStateIdle);
        if (network_.ReconnectPending()) {
            const unsigned delay_seconds = network_.RetryAfterFailure(esp_timer_get_time());
            ESP_LOGW(TAG, "WebSocket reconnect failed; next attempt in %u seconds", delay_seconds);
        }
    });
}

void Application::HandleActivationDoneEvent() {
    ESP_LOGI(TAG, "Activation done");

    LogMemorySnapshot("activation_done");
    SystemInfo::PrintHeapStats();
    SetDeviceState(kDeviceStateIdle);

    has_server_time_ = ota_ && ota_->HasServerTime();

    // Protocol start may have already raised MAIN_EVENT_ERROR. Do not replace
    // that alert with the "ready" UI/sound — the main loop can process both
    // events back-to-back because the activation task is lower priority.
    const bool has_error = HasLastErrorMessage();
    if (!startup_completed_) {
        startup_completed_ = true;
        pending_startup_wake_word_hint_ = !has_error;
    }
    if (!has_error) {
        auto display = Board::GetInstance().GetDisplay();
        const std::string version = ota_ ? ota_->GetCurrentVersion() : esp_app_get_description()->version;
        std::string message = std::string(Lang::Strings::VERSION) + version;
        display->ShowNotification(message.c_str());
        display->SetChatMessage("system", "");
    }

    // Release OTA object after activation is complete
    ota_.reset();
    LogMemorySnapshot("after_ota_release");
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);

    if (!has_error) {
        Schedule([this]() {
            // Play the success sound to indicate the device is ready
            audio_service_.PlaySound(Lang::Sounds::OGG_SUCCESS);
        });
    }
}

void Application::ActivationTask() {
    // Apply installed assets independently of provisioning.
    CheckAssetsVersion();

    bool direct = false;
    bool use_mqtt = false;
#if CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
    using stackchan::config::server_boot::Protocol;
    const auto stored = stackchan::config::server_boot::ReadDirectProtocol();
    if (stored != Protocol::Legacy) {
        direct = true;
        use_mqtt = stored == Protocol::Mqtt;
        ESP_LOGI(TAG, "Starting directly from stored %s configuration", use_mqtt ? "MQTT" : "WebSocket");
        // OTA no longer supplies the clock. Existing SNTP/RTC sync remains.
        GetHAL().startSntp();
    }
#endif
    if (!direct) {
        // Transitional fallback until independent Wi-Fi/server setup is ready.
        ota_ = std::make_unique<Ota>();
        CheckNewVersion();
        use_mqtt = ota_->HasMqttConfig() || !ota_->HasWebsocketConfig();
        if (!ota_->HasMqttConfig() && !ota_->HasWebsocketConfig()) {
            ESP_LOGW(TAG, "No protocol specified in the OTA config, using MQTT");
        }
    }

    InitializeProtocol(use_mqtt);
    xEventGroupSetBits(event_group_, MAIN_EVENT_ACTIVATION_DONE);
}

void Application::CheckAssetsVersion() {
    // Only allow CheckAssetsVersion to be called once
    if (assets_version_checked_) {
        return;
    }
    assets_version_checked_ = true;

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto& assets = Assets::GetInstance();

    if (!assets.partition_valid()) {
        ESP_LOGW(TAG, "Assets partition is disabled for board %s", BOARD_NAME);
        return;
    }

    // Self-hosted operation: do not consume a pending download_url on boot.
    // Assets::Apply below is still required for the installed UI/voice assets.
    // Apply existing assets without checking for or downloading updates.
    assets.Apply();
    display->SetChatMessage("system", "");
    // "robot_2" is declared only by a board shipping its own pack: esp-vocat maps it to
    // neutral.eaf, and the rgb-matrix display special-cases the string. None of the shared
    // esp_emote_assets packs (320_240, 360_360, 1024_600) declares it, so on every board that
    // uses one this call fails, logs two errors and leaves whatever face was already up.
    // Fall back to an emotion all three packs do declare.
    if (!display->SetEmotion("robot_2")) {
        display->SetEmotion("neutral");
    }
}

void Application::CheckNewVersion() {
    const int MAX_RETRY = 10;
    int retry_count = 0;
    int challenge_rounds = 0;
    int retry_delay = 10;  // Initial retry delay in seconds

    auto& board = Board::GetInstance();
    while (true) {
        auto display = board.GetDisplay();
        display->SetStatus(Lang::Strings::ACTIVATION);

        auto check = ota_->CheckVersion();
        if (!check) {
            retry_count++;
            if (retry_count >= MAX_RETRY) {
                ESP_LOGE(TAG, "Too many retries, exit version check");
                return;
            }

            const auto& err = check.error();
            char error_message[160];
            int error_message_length =
                snprintf(error_message, sizeof(error_message), "%s", err.ToString().c_str());
            if (error_message_length < 0 ||
                error_message_length >= static_cast<int>(sizeof(error_message))) {
                snprintf(error_message, sizeof(error_message), "%s", err.Message());
            }

            char buffer[320];
            int alert_message_length =
                snprintf(buffer, sizeof(buffer), Lang::Strings::CHECK_NEW_VERSION_FAILED,
                         retry_delay, error_message);
            if (alert_message_length < 0 ||
                alert_message_length >= static_cast<int>(sizeof(buffer))) {
                snprintf(buffer, sizeof(buffer), "%s", err.Message());
            }
            Alert(Lang::Strings::ERROR, buffer, "cloud_off", Lang::Sounds::OGG_EXCLAMATION);

            ESP_LOGW(TAG, "Check new version failed, retry in %d seconds (%d/%d)", retry_delay,
                     retry_count, MAX_RETRY);
            for (int i = 0; i < retry_delay; i++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
                if (GetDeviceState() == kDeviceStateIdle) {
                    break;
                }
            }
            retry_delay *= 2;  // Double the retry delay
            continue;
        }
        retry_count = 0;
        retry_delay = 10;  // Reset retry delay

        // The endpoint response also provisions the WebSocket target.
        // Never auto-install firmware even if a version/force flag is returned.
        // Preserve partition confirmation to avoid bootloader rollback.
        // Mark the current version as valid
        ota_->MarkCurrentVersionValid();
        if (ota_->RequiresAppBinding()) {
            GetHAL().requestAppSetup();
        }
        if (!ota_->HasActivationChallenge()) {
            // Exit the loop if done checking new version
            break;
        }

        display->SetStatus(Lang::Strings::ACTIVATION);
        // Keep automatic device authentication bounded; manual binding uses the App.
        if (++challenge_rounds > 3) {
            GetHAL().requestAppSetup();
        }

        // This will block the loop until the activation is done or timeout
        for (int i = 0; i < 10; ++i) {
            ESP_LOGI(TAG, "Activating... %d/%d", i + 1, 10);
            esp_err_t err = ota_->Activate();
            if (err == ESP_OK) {
                break;
            } else if (err == ESP_ERR_TIMEOUT) {
                vTaskDelay(pdMS_TO_TICKS(3000));
            } else {
                vTaskDelay(pdMS_TO_TICKS(10000));
            }
            if (GetDeviceState() == kDeviceStateIdle) {
                break;
            }
        }
    }
}

void Application::InitializeProtocol(bool use_mqtt) {
    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto codec = board.GetAudioCodec();

    display->SetStatus(Lang::Strings::LOADING_PROTOCOL);

    is_websocket_protocol_ = false;
    network_.CancelReconnect();
    if (use_mqtt) {
        protocol_ = std::make_unique<MqttProtocol>();
    } else {
        protocol_ = std::make_unique<WebsocketProtocol>();
        is_websocket_protocol_ = true;
    }

    if (is_websocket_protocol_) {
        protocol_->OnDisconnected([this]() {
            const DeviceState lost_state = GetDeviceState();
            if (IsAnnouncementActive() ||
                (lost_state != kDeviceStateListening && lost_state != kDeviceStateSpeaking)) return;
            const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
            std::lock_guard<std::mutex> lock(mutex_);
            unexpected_audio_loss_generation_ = generation;
        });
    }
    protocol_->OnConnected([this]() { Schedule([this]() { DismissAlert(); }); });

    protocol_->OnNetworkError([this](const std::string& message) {
        if (connection_attempt_.RecordError(message)) return;
        SetLastErrorMessage(message);
        xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
    });

    protocol_->OnIncomingAudio([this](std::unique_ptr<AudioStreamPacket> packet) {
        stackchan::contention::Scope contention_rx(stackchan::contention::Kind::Rx);
        const size_t bytes = packet ? packet->payload.size() : 0;
        HandleIncomingTtsAudio(std::move(packet));
        contention_rx.Finish(bytes);
    });

    protocol_->OnAudioChannelOpened([this, codec]() {
        const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
        if (is_websocket_protocol_) remote_mcp_generation_.store(generation);
        Schedule([this, codec, generation]() {
            if (!protocol_ || protocol_->connection_generation() != generation ||
                !protocol_->IsAudioChannelOpened() || connection_attempt_.Canceling()) return;
            auto& board = Board::GetInstance();
            board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
            // WebSocket uses this callback after server hello; unlike MQTT it
            // does not invoke OnConnected(). Clear a previous connection error
            // without resetting the connecting/listening UI or other subtitles.
            if (HasLastErrorMessage()) {
                DismissAlert();
                board.GetDisplay()->SetChatMessage("system", "");
            }
            if (protocol_->server_sample_rate() != codec->output_sample_rate()) {
                ESP_LOGW(TAG,
                         "Server sample rate %d does not match device output sample rate %d, "
                         "resampling may cause distortion",
                         protocol_->server_sample_rate(), codec->output_sample_rate());
            }
        });
    });

    protocol_->OnAudioChannelClosed([this]() {
        const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
        if (is_websocket_protocol_) {
            unsigned expected = generation;
            remote_mcp_generation_.compare_exchange_strong(expected, 0);
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool reconnect = is_websocket_protocol_ && generation != 0 &&
                                   unexpected_audio_loss_generation_ == generation;
            if (!audio_channel_closure_.pending || generation >= audio_channel_closure_.generation) {
                audio_channel_closure_ = {generation, reconnect, true};
            }
            if (unexpected_audio_loss_generation_ == generation) unexpected_audio_loss_generation_ = 0;
        }
        xEventGroupSetBits(event_group_, MAIN_EVENT_AUDIO_CHANNEL_CLOSED);
    });

    protocol_->OnIncomingJson([this, display](const cJSON* root) {
        // Parse JSON data
        auto type = cJSON_GetObjectItem(root, "type");
        if (!cJSON_IsString(type)) {
            ESP_LOGW(TAG, "Incoming JSON message has no type");
            return;
        }
        if (strcmp(type->valuestring, "notify") == 0) {
            auto audio_url = cJSON_GetObjectItem(root, "audio_url");
            if (!cJSON_IsString(audio_url) || audio_url->valuestring[0] == '\0') {
                ESP_LOGW(TAG, "Notify message requires audio_url");
                return;
            }

            std::vector<NotifySubtitle> subtitles;
            auto subtitles_json = cJSON_GetObjectItem(root, "subtitles");
            if (subtitles_json != nullptr && !cJSON_IsArray(subtitles_json)) {
                ESP_LOGW(TAG, "Notify subtitles must be an array");
                return;
            }
            if (cJSON_IsArray(subtitles_json)) {
                cJSON* item = nullptr;
                cJSON_ArrayForEach (item, subtitles_json) {
                    auto start_ms = cJSON_GetObjectItem(item, "start_ms");
                    auto text = cJSON_GetObjectItem(item, "text");
                    if (!cJSON_IsNumber(start_ms) || start_ms->valuedouble < 0 ||
                        start_ms->valuedouble > std::numeric_limits<uint32_t>::max() ||
                        !cJSON_IsString(text)) {
                        ESP_LOGW(TAG, "Ignoring invalid notify subtitle");
                        continue;
                    }
                    subtitles.push_back({.start_ms = static_cast<uint32_t>(start_ms->valuedouble),
                                         .text = text->valuestring});
                }
            }

            Schedule([this, url = std::string(audio_url->valuestring),
                      subtitles = std::move(subtitles)]() mutable {
                StartNotification(std::move(url), std::move(subtitles));
            });
        } else if (strcmp(type->valuestring, "glyphs") == 0) {
            // The server can send extra glyph batches before a subtitle.
            // Parse verifies the frame against the advertised font profile.
            std::vector<TextGlyph> glyphs;
            uint8_t bpp = 0;
            if (TextGlyphPayload::Parse(root, glyphs, bpp) && !glyphs.empty()) {
                Schedule([display, glyphs = std::move(glyphs), bpp]() {
                    display->AddTextGlyphs(glyphs, bpp);
                });
            }
        } else if (strcmp(type->valuestring, "speak") == 0) {
            auto state = cJSON_GetObjectItem(root, "state");
            auto kind = cJSON_GetObjectItem(root, "kind");
            if (cJSON_IsString(state)) {
                const char* phase = strcmp(state->valuestring, "completed") == 0 ?
                    "server_stream_completed" : state->valuestring;
                const auto logged_event = speech_event_.Current();
                const unsigned logged_generation = protocol_ ? protocol_->callback_generation() : 0;
                const auto managed = logged_generation && logged_event.transport_generation == logged_generation ? logged_event.activity.generation : 0;
                ESP_LOGI(TAG, "[SPEECH] kind=%s phase=%s managed_id=%lu session=%s",
                         AnnouncementLogTag(cJSON_IsString(kind) ? kind->valuestring :
                           AnnouncementTag(logged_event.kind)),
                         phase, static_cast<unsigned long>(managed), protocol_ ? protocol_->session_id().c_str() : "");
                if (strcmp(state->valuestring, "error") == 0 || strcmp(state->valuestring, "skipped") == 0) {
                    auto message = cJSON_GetObjectItem(root, "message");
                    const char* reason = "unknown";
                    // Only fixed server result codes are recorded, never arbitrary text.
                    static constexpr const char* known[] = {"no_recent_conversation", "generation_failed",
                        "no_audio", "unavailable", "announcement busy", "invalid announcement",
                        "Gemini Live provider required"};
                    if (cJSON_IsString(message)) {
                        for (auto code : known)
                            if (strcmp(message->valuestring, code) == 0) { reason = code; break; }
                    }
                    const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
                    const auto event = speech_event_.Current();
                    const bool skip = event.kind == AnnouncementKind::ConversationRemark &&
                        strcmp(reason, "no_recent_conversation") == 0;
                    if (event.id && event.transport_generation == generation &&
                        !ScheduleMainTask([this, generation, event, reason, skip]() {
                            if (!speech_event_.Matches(event.id) || !protocol_ ||
                                protocol_->connection_generation() != generation) return;
                            ESP_LOGI(TAG, "[SPEECH] kind=%s phase=%s managed_id=%lu reason=%s", AnnouncementTag(event.kind),
                                     skip ? "skipped" : "error_detail", static_cast<unsigned long>(event.activity.generation), reason);
                            FinishAnnouncement(skip ? "skipped_no_recent_conversation" : "server_error", event.id);
                        }, true)) ReportPlaybackQueueOverflow();
                }
            }
        } else if (strcmp(type->valuestring, "tts") == 0) {
            auto state = cJSON_GetObjectItem(root, "state");
            if (!cJSON_IsString(state)) {
                return;
            }
            auto speech_kind = cJSON_GetObjectItem(root, "kind");
            const char* kind_tag = cJSON_IsString(speech_kind) ?
                                   speech_kind->valuestring : "conversation";
            if (strcmp(state->valuestring, "start") == 0 ||
                strcmp(state->valuestring, "stop") == 0) {
                const auto event = speech_event_.Current();
                const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
                // A stale socket callback must not identify the next utterance.
                const auto managed = generation && event.transport_generation == generation ? event.activity.generation : 0;
                ESP_LOGI(TAG, "[SPEECH] kind=%s phase=tts_%s managed_id=%lu transport=ws12800",
                         AnnouncementLogTag(kind_tag), state->valuestring, static_cast<unsigned long>(managed));
            }
            if (strcmp(state->valuestring, "start") == 0) {
                const bool normal = cJSON_IsString(speech_kind) &&
                    strcmp(speech_kind->valuestring, "conversation") == 0;
                const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
                PrepareTtsStart();
                if (!ScheduleMainTask([this, normal, generation]() {
                    if (!protocol_ || protocol_->connection_generation() != generation) return;
                    const auto event = speech_event_.Current();
                    if (event.id && event.transport_generation != generation) return;
                    normal_tts_generation_ = normal && !IsAnnouncementActive() ? generation : 0;
                    tts_remark_session_.clear();
                    aborted_ = false;
                    tts_stop_pending_ = false;
                    ActivateTtsPlayback();
                    if (event.id && GetDeviceState() == kDeviceStateSpeaking)
                        speech_event_.Advance(event.id, SpeechEventPhase::Playing);
                }, true)) {
                    ReportTtsDiagnostics("schedule_failed", true);
                    ClearPendingTtsAudio();
                    ReportPlaybackQueueOverflow();
                }
            } else if (strcmp(state->valuestring, "stop") == 0) {
                // The final PCM drain report contains the same cumulative
                // counters; retain interim stall/error diagnostics separately.
#if !CONFIG_BOARD_TYPE_STACKCHAN && !CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
                ReportTtsDiagnostics("tts_stop");
#endif
                const auto remark = cJSON_GetObjectItem(root, "remark_session");
                const bool normal = cJSON_IsString(speech_kind) &&
                    strcmp(speech_kind->valuestring, "conversation") == 0;
                const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
                std::string authorization;
                if (normal && cJSON_IsString(remark) && std::strlen(remark->valuestring) == 36)
                    authorization = remark->valuestring;
                if (!ScheduleMainTask([this, generation, authorization = std::move(authorization)]() {
                    if (!protocol_ || protocol_->connection_generation() != generation) return;
                    const auto speech = speech_event_.Current();
                    if (GetDeviceState() != kDeviceStateSpeaking ||
                        (speech.id && speech.transport_generation != generation)) return;
                    tts_remark_session_.clear();
                    if (!authorization.empty() && !IsAnnouncementActive() && !aborted_ &&
                        generation != 0 && normal_tts_generation_ == generation && protocol_ &&
                        protocol_->connection_generation() == generation &&
                        protocol_->session_id() == authorization) {
                        tts_remark_session_ = authorization;
                    }
                    normal_tts_generation_ = 0;
                    if (!audio_service_.IsPlaybackIdle()) {
                        if (speech.id)
                            speech_event_.Advance(speech.id, SpeechEventPhase::Draining);
                        tts_stop_pending_ = true;
                        ESP_LOGI(TAG, "TTS stop received; awaiting PCM playback drain");
                        return;
                    }
                    tts_stop_pending_ = false;
                    if (speech.id) FinishAnnouncement("completed", speech.id);
                    else FinishConversationPlayback();
                }, true)) {
                    ReportPlaybackQueueOverflow();
                }
            } else if (strcmp(state->valuestring, "sentence_start") == 0) {
                auto text = cJSON_GetObjectItem(root, "text");
                if (cJSON_IsString(text)) {
                    std::vector<TextGlyph> glyphs;
                    uint8_t bpp = 0;
                    if (!TextGlyphPayload::Parse(root, glyphs, bpp)) {
                        glyphs.clear();
                    }
                    if (std::strcmp(AnnouncementLogTag("monologue"), "weather_change") == 0) {
                        const auto event = speech_event_.Current();
                        const unsigned generation = protocol_ ? protocol_->callback_generation() : 0;
                        const auto managed = generation && event.transport_generation == generation ? event.activity.generation : 0;
                        ESP_LOGI(TAG, "[SPEECH] kind=weather_change phase=subtitle managed_id=%lu text=%s",
                                 static_cast<unsigned long>(managed), text->valuestring);
                    } else
                        ESP_LOGI(TAG, "<< %s", text->valuestring);
                    Schedule([display, message = std::string(text->valuestring),
                              glyphs = std::move(glyphs), bpp]() {
                        display->AddTextGlyphs(glyphs, bpp);
                        display->SetChatMessage("assistant", message.c_str());
                    });
                }
            }
        } else if (strcmp(type->valuestring, "stt") == 0) {
            auto text = cJSON_GetObjectItem(root, "text");
            if (cJSON_IsString(text)) {
                std::vector<TextGlyph> glyphs;
                uint8_t bpp = 0;
                if (!TextGlyphPayload::Parse(root, glyphs, bpp)) {
                    glyphs.clear();
                }
                ESP_LOGI(TAG, ">> %s", text->valuestring);
                Schedule([display, message = std::string(text->valuestring),
                          glyphs = std::move(glyphs), bpp]() {
                    display->AddTextGlyphs(glyphs, bpp);
                    display->SetChatMessage("user", message.c_str());
                });
            }
        } else if (strcmp(type->valuestring, "llm") == 0) {
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(emotion)) {
                Schedule([display, emotion_str = std::string(emotion->valuestring)]() {
                    display->SetEmotion(emotion_str.c_str());
                });
            }
        } else if (strcmp(type->valuestring, "mcp") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            if (cJSON_IsObject(payload)) {
                if (is_websocket_protocol_ && protocol_) {
                    const unsigned generation = protocol_->callback_generation();
                    // Inventory replies can arrive during the hello handoff;
                    // send on the main task only if the same socket is open.
                    auto current = [this, generation]() {
                        return generation != 0 && remote_mcp_generation_.load() == generation;
                    };
                    McpServer::GetInstance().ParseMessage(payload,
                        [this, generation](const std::string& response) {
                            Schedule([this, generation, response]() {
                                if (!protocol_ || protocol_->connection_generation() != generation ||
                                    !protocol_->IsAudioChannelOpened() || connection_attempt_.Canceling()) return;
                                protocol_->SendMcpMessage(response);
                                if (mcp_broadcast_callback_) mcp_broadcast_callback_(response);
                            });
                        }, current);
                } else {
                    McpServer::GetInstance().ParseMessage(payload);
                }
            }
        } else if (strcmp(type->valuestring, "system") == 0) {
            auto command = cJSON_GetObjectItem(root, "command");
            if (cJSON_IsString(command)) {
                ESP_LOGI(TAG, "System command: %s", command->valuestring);
                if (strcmp(command->valuestring, "reboot") == 0) {
                    // Do a reboot if user requests a OTA update
                    Schedule([this]() { Reboot(); });
                } else {
                    ESP_LOGW(TAG, "Unknown system command: %s", command->valuestring);
                }
            }
        } else if (strcmp(type->valuestring, "alert") == 0) {
            auto status = cJSON_GetObjectItem(root, "status");
            auto message = cJSON_GetObjectItem(root, "message");
            auto emotion = cJSON_GetObjectItem(root, "emotion");
            if (cJSON_IsString(status) && cJSON_IsString(message) && cJSON_IsString(emotion)) {
                Alert(status->valuestring, message->valuestring, emotion->valuestring,
                      Lang::Sounds::OGG_VIBRATION);
            } else {
                ESP_LOGW(TAG, "Alert command requires status, message and emotion");
            }
#if CONFIG_RECEIVE_CUSTOM_MESSAGE
        } else if (strcmp(type->valuestring, "custom") == 0) {
            auto payload = cJSON_GetObjectItem(root, "payload");
            CJsonStringUniquePtr root_json(cJSON_PrintUnformatted(root));
            ESP_LOGI(TAG, "Received custom message: %s", root_json ? root_json.get() : "");
            if (cJSON_IsObject(payload)) {
                CJsonStringUniquePtr payload_json(cJSON_PrintUnformatted(payload));
                if (payload_json) {
                    Schedule(
                        [this, display, payload_str = std::string(payload_json.get())]() {
                            display->SetChatMessage("system", payload_str.c_str());
                        });
                }
            } else {
                ESP_LOGW(TAG, "Invalid custom message format: missing payload");
            }
#endif
        } else {
            ESP_LOGW(TAG, "Unknown message type: %s", type->valuestring);
        }
    });

    protocol_->Start();
}

void Application::HandleAudioChannelClosedEvent() {
    AudioChannelClosure closure;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closure = audio_channel_closure_;
        audio_channel_closure_ = {};
    }
    if (!closure.pending || connection_attempt_.Busy() || !protocol_ ||
        protocol_->connection_generation() != closure.generation) return;
    // A queued event or one using a different transport does not own this
    // close notification. Local PCM never owns a network transport.
    const auto event = speech_event_.Current();
    if (event.id) {
        if (event.transport_generation && event.transport_generation == closure.generation)
            FinishAnnouncement("transport_closed", event.id);
        return;
    }
    if (closure.reconnect) {
        conversation_result_ = AudioActivityResult::Failed;
        network_.ScheduleReconnect(esp_timer_get_time());
        ESP_LOGW(TAG, "Unexpected WebSocket loss while chatting; reconnect scheduled in 2 seconds");
    }
    Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
    ReportTtsDiagnostics("transport_closed", true);
    normal_tts_generation_ = 0;
    tts_remark_session_.clear();
    if (GetDeviceState() == kDeviceStateSpeaking) ClearConversationRemark();
    ClearPendingTtsAudio();
    tts_stop_pending_ = false;
    auto display = Board::GetInstance().GetDisplay();
    if (!announcement_subtitles_linger_) display->SetChatMessage("system", "");
    SetDeviceState(kDeviceStateIdle);
    // A prior socket close may be delivered after the queued UI
    // events. Resume the wake-word only from the clock tick, after
    // all old transport callbacks have settled.
}

void Application::Alert(const char* status, const char* message, const char* emotion,
                        const std::string_view& sound) {
    ESP_LOGW(TAG, "Alert [%s] %s: %s", emotion, status, message);
    auto display = Board::GetInstance().GetDisplay();
    display->SetStatus(status);
    display->SetEmotion(emotion);
    display->SetChatMessage("system", message);
    if (!sound.empty()) {
        audio_service_.PlaySound(sound);
    }
}

void Application::DismissAlert() {
    ClearLastErrorMessage();
    if (GetDeviceState() == kDeviceStateIdle) {
        auto display = Board::GetInstance().GetDisplay();
        display->SetStatus(Lang::Strings::STANDBY);
        display->SetEmotion("neutral");
        display->SetChatMessage("system", "");
    }
}

void Application::ToggleChatState() { xEventGroupSetBits(event_group_, MAIN_EVENT_TOGGLE_CHAT); }

void Application::StartListening() { xEventGroupSetBits(event_group_, MAIN_EVENT_START_LISTENING); }

void Application::StopListening() { xEventGroupSetBits(event_group_, MAIN_EVENT_STOP_LISTENING); }

void Application::HandleToggleChatEvent() {
    if (low_battery_mode_.load()) return;
    if (connection_attempt_.Busy() && GetDeviceState() == kDeviceStateIdle) return;
    if (DeferForWakeReply(DeferredWakeReplyAction::Toggle)) return;
    auto state = GetDeviceState();

    if (state == kDeviceStateNotifying) {
        StopNotification();
        state = kDeviceStateIdle;
    }

    if (state == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (state == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    } else if (state == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }

    if (state == kDeviceStateIdle) {
        ListeningMode mode = GetDefaultListeningMode();
        if (!AudioChannelReady()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this, mode]() { ContinueOpenAudioChannel(mode); });
            return;
        }
        SetListeningMode(mode);
    } else if (state == kDeviceStateSpeaking) {
        AbortSpeaking(kAbortReasonNone);
    } else if (state == kDeviceStateListening) {
        CloseAudioChannel();
    }
}

void Application::ContinueOpenAudioChannel(ListeningMode mode) {
    if (low_battery_mode_.load()) return;
    // Check state again in case it was changed during scheduling
    if (GetDeviceState() != kDeviceStateConnecting) {
        return;
    }

    // Switch to performance mode before connecting to reduce latency
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);

    ConnectAudioChannel(false, [this, mode](bool opened) {
        if (GetDeviceState() != kDeviceStateConnecting) return;
        if (!opened) {
            Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
            conversation_result_ = AudioActivityResult::Failed;
            SetDeviceState(kDeviceStateIdle);
            return;
        }
        network_.CancelReconnect();
        SetListeningMode(mode);
    });
}

void Application::HandleStartListeningEvent() {
    if (low_battery_mode_.load()) return;
    if (connection_attempt_.Busy() && GetDeviceState() == kDeviceStateIdle) return;
    if (DeferForWakeReply(DeferredWakeReplyAction::Start)) return;
    auto state = GetDeviceState();

    if (state == kDeviceStateNotifying) {
        StopNotification();
        state = kDeviceStateIdle;
    }

    if (state == kDeviceStateActivating) {
        SetDeviceState(kDeviceStateIdle);
        return;
    } else if (state == kDeviceStateWifiConfiguring) {
        audio_service_.EnableAudioTesting(true);
        SetDeviceState(kDeviceStateAudioTesting);
        return;
    }

    if (!protocol_) {
        ESP_LOGE(TAG, "Protocol not initialized");
        return;
    }

    if (state == kDeviceStateIdle) {
        if (!AudioChannelReady()) {
            SetDeviceState(kDeviceStateConnecting);
            // Schedule to let the state change be processed first (UI update)
            Schedule([this]() { ContinueOpenAudioChannel(kListeningModeManualStop); });
            return;
        }
        SetListeningMode(kListeningModeManualStop);
    } else if (state == kDeviceStateSpeaking) {
        AbortSpeaking(kAbortReasonNone);
        SetListeningMode(kListeningModeManualStop);
    }
}

void Application::HandleStopListeningEvent() {
    if (deferred_wake_reply_action_.exchange(DeferredWakeReplyAction::None) != DeferredWakeReplyAction::None) {
        deferred_wake_reply_word_.clear();
        if (GetDeviceState() == kDeviceStateIdle && !low_battery_mode_.load())
            audio_service_.EnableWakeWordDetection(true);
    }
    auto state = GetDeviceState();

    if (state == kDeviceStateNotifying) {
        StopNotification();
    } else if (state == kDeviceStateAudioTesting) {
        audio_service_.EnableAudioTesting(false);
        SetDeviceState(kDeviceStateWifiConfiguring);
        return;
    } else if (state == kDeviceStateConnecting && connection_attempt_.Busy() && !IsAnnouncementActive()) {
        conversation_result_ = AudioActivityResult::Canceled;
        network_.CancelReconnect();
        CancelConnecting();
    } else if (state == kDeviceStateListening) {
        if (protocol_) {
            protocol_->SendStopListening();
        }
        SetDeviceState(kDeviceStateIdle);
    }
}

void Application::HandleWakeWordDetectedEvent() {
    if (low_battery_mode_.load()) return;
    if (DeferForWakeReply(DeferredWakeReplyAction::Detected)) return;
    if (speech_event_.CurrentKind() == AnnouncementKind::WakeReply) return;
    if (!protocol_) {
        return;
    }

    auto state = GetDeviceState();
    // An already queued detector callback can arrive after a state change.
    // Do not let it abort an active conversation or re-enable wake detection.
    if (SuppressConversationWakeWord(state, IsStandaloneSpeechActive())) {
        audio_service_.EnableWakeWordDetection(false);
        return;
    }
    ClearConversationRemark();
    auto wake_word = audio_service_.GetLastWakeWord();
    // Board-specific perception runs independently and must not delay the
    // normal wake-word state transition or audio-channel connection.
    if (state == kDeviceStateIdle || state == kDeviceStateNotifying || state == kDeviceStateSpeaking ||
        state == kDeviceStateListening || IsAnnouncementActive()) {
        if (!BeginConversationActivity()) {
            ESP_LOGI(TAG, "Wake word detected: %s (state: %d)", wake_word.c_str(), (int)state);
            audio_service_.EnableWakeWordDetection(true);
            return;
        }
    }
    ESP_LOGI(TAG, "Wake word detected: %s (state: %d) managed_id=%lu", wake_word.c_str(), (int)state,
             static_cast<unsigned long>(conversation_activity_.generation));
    Board::GetInstance().OnWakeWordDetected();

    const auto active_kind = speech_event_.CurrentKind();
    const bool interrupting_monologue = active_kind == AnnouncementKind::Monologue ||
        active_kind == AnnouncementKind::WeatherChange || active_kind == AnnouncementKind::ConversationRemark;
    if (interrupting_monologue || active_kind == AnnouncementKind::DrowsyReply) {
        pending_wake_word_greeting_kind_ = "interrupt_reply";
        pending_wake_word_greeting_ = interrupting_monologue && state == kDeviceStateSpeaking
            ? (esp_random() % 8 == 0 ? "あ、いや、なんでもない。" : "あ、ごめん。なになに？") : "";
        pending_wake_word_since_us_ = pending_wake_word_greeting_.empty() ? 0 : esp_timer_get_time();
        wake_word_after_announcement_ = wake_word;
        wake_word_handoff_pending_ = true;
        if (AudioChannelReady()) protocol_->SendAbortSpeaking(kAbortReasonWakeWordDetected);
        FinishAnnouncement("canceled_wake_word");
        return;
    }
    const bool sleep_sound_connection =
        (state == kDeviceStateConnecting || state == kDeviceStateSpeaking) &&
        (active_kind == AnnouncementKind::Snore || active_kind == AnnouncementKind::SleepTalk);
    if (sleep_sound_connection) {
        // The wake word takes precedence even if its configured greeting is
        // blank or temporarily unavailable: it must still reach listening.
        // Never apply this special interruption to normal conversations.
        const std::string greeting = wake_word_announcement_provider_
            ? wake_word_announcement_provider_() : std::string{};
        pending_wake_word_greeting_ = greeting;
        pending_wake_word_greeting_kind_ = "wake_word";
        pending_wake_word_since_us_ = greeting.empty() ? 0 : esp_timer_get_time();
        wake_word_after_announcement_ = wake_word;
        wake_word_handoff_pending_ = true;
        ESP_LOGI(TAG, "[SPEECH] kind=wake_word phase=interrupt_sleep_sound greeting=%s",
                 greeting.empty() ? "skipped" : "pending");
        CancelSleepAnnouncement();
        return;
    }

    if (active_kind != AnnouncementKind::None) {
        // A queued event has no transport yet. For one already running,
        // the normal wake handoff waits for the close callback to settle.
        if (state == kDeviceStateIdle) {
            FinishAnnouncement("canceled_wake_word");
        } else {
            wake_word_after_announcement_ = wake_word;
            wake_word_handoff_pending_ = true;
            if (AudioChannelReady()) protocol_->SendAbortSpeaking(kAbortReasonWakeWordDetected);
            FinishAnnouncement("canceled_wake_word");
            return;
        }
    }

    if (state == kDeviceStateIdle) {
        // Sleep-only S3 greeting: do not begin microphone capture until its
        // dedicated text-only Live turn and PCM playback have completed.
        if (wake_word_announcement_provider_) {
            const std::string greeting = wake_word_announcement_provider_();
            if (!greeting.empty() && RequestAnnouncement("wake_word", greeting.c_str())) {
                wake_word_after_announcement_ = wake_word;
                wake_word_handoff_pending_ = true;
                ESP_LOGI(TAG, "[SPEECH] kind=wake_word phase=queued_before_listening");
                return;
            }
        }
        if (!PlayWakeReply(wake_word)) BeginWakeWordInvoke(wake_word);
    } else if (state == kDeviceStateNotifying) {
        StopNotification();
        BeginWakeWordInvoke(wake_word);
    } else if (state == kDeviceStateSpeaking || state == kDeviceStateListening) {
        AbortSpeaking(kAbortReasonWakeWordDetected);
        // Clear send queue to avoid sending residues to server
        audio_service_.DiscardSendQueue();

        if (state == kDeviceStateListening) {
            protocol_->SendStartListening(GetDefaultListeningMode());
            audio_service_.ResetDecoder();
            audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
            // Re-enable wake word detection as it was stopped by the detection itself
            audio_service_.EnableWakeWordDetection(true);
        } else {
            // Play popup sound and start listening again
            play_popup_on_listening_ = true;
            SetListeningMode(GetDefaultListeningMode());
        }
    } else if (state == kDeviceStateActivating) {
        // Restart the activation check if the wake word is detected during activation
        SetDeviceState(kDeviceStateIdle);
    }
}

bool Application::DeferForWakeReply(DeferredWakeReplyAction action) {
    // Cancel a pending SD job, but never wait for an in-progress save.
    if (!wake_reply_cache_.Busy()) {
        if (wake_reply_cache_.Saving()) wake_reply_cache_.Cancel();
        return false;
    }
    wake_reply_cache_.Cancel();
    network_.CancelReconnect();
    deferred_wake_reply_action_.store(action);
    return true;
}

void Application::ResumeWakeReplyDeferred() {
    if (wake_reply_cache_.Busy()) return;
    const auto action = deferred_wake_reply_action_.exchange(DeferredWakeReplyAction::None);
    if (action == DeferredWakeReplyAction::None) return;
    auto word = std::move(deferred_wake_reply_word_);
    deferred_wake_reply_word_.clear();
    if (low_battery_mode_.load() || GetDeviceState() != kDeviceStateIdle) return;
    switch (action) {
        case DeferredWakeReplyAction::Detected: HandleWakeWordDetectedEvent(); break;
        case DeferredWakeReplyAction::Toggle: HandleToggleChatEvent(); break;
        case DeferredWakeReplyAction::Start: HandleStartListeningEvent(); break;
        case DeferredWakeReplyAction::Invoke: BeginWakeWordInvoke(word); break;
        default: break;
    }
}

void Application::TickWakeReplyPreparation() {
    const bool manual = wake_reply_cache_.ExplicitPreparation();
    const bool board_allowed = manual
        ? (stackchan_wake_reply_manual_prepare_allowed && stackchan_wake_reply_manual_prepare_allowed())
        : (stackchan_wake_reply_prepare_allowed && stackchan_wake_reply_prepare_allowed());
    if (wake_reply_cache_.Busy()) {
        if (low_battery_mode_.load() || !network_.Connected() || !board_allowed)
            wake_reply_cache_.Cancel();
        return;
    }
    const auto waiting = [this](const char* status) {
        wake_reply_cache_.SetWaitingStatus(status);
    };
    if (low_battery_mode_.load()) return waiting("waiting_power");
    if (!startup_completed_ || pending_startup_wake_word_hint_)
        return waiting("waiting_startup");
    if (!network_.Connected() || !is_websocket_protocol_ || !protocol_)
        return waiting("waiting_network");
    if (connection_attempt_.Busy() || network_.ReconnectPending() || wake_word_handoff_pending_ ||
        deferred_wake_reply_action_.load() != DeferredWakeReplyAction::None ||
        GetDeviceState() != kDeviceStateIdle || IsAnnouncementActive())
        return waiting("waiting_conversation");
    if (!board_allowed) return waiting("waiting_mode");
    // A previous error message is UI history, not an active conversation.
    // Keep the original conservative rule for automatic boot preparation.
    if (!manual && HasLastErrorMessage()) return waiting("waiting_error");
    if (!audio_service_.IsPlaybackIdle() || notify_player_.IsBusy())
        return waiting("waiting_audio");
    std::lock_guard<std::mutex> admission(wake_reply_admission_mutex_);
    if (IsAnnouncementActive()) return waiting("waiting_conversation");
    auto* ws = static_cast<WebsocketProtocol*>(protocol_.get());
    if (ws->HasTransport()) {
        // Remote EOF can leave a disconnected transport object attached.
        // Only an explicit request may release it; never close a live socket.
        if (!manual || ws->HasConnectedTransport()) return waiting("waiting_transport");
        ws->CloseAudioChannel(false);
    }
    if (wake_reply_cache_.Saving()) return waiting("waiting_storage");
    // Explicit generation takes priority over starting a deferred SD write.
    if (!manual && wake_reply_cache_.StartSave()) return;
    if (!wake_reply_cache_.PreparationRequested()) return;
    auto activity = BeginActivity(AudioActivityType::WakeReplyPreparation);
    if (!activity) return waiting("waiting_conversation");
    if (!wake_reply_cache_.Start(activity.generation, [this, activity](AudioActivityResult result) {
        FinishActivity(activity, result);
        xEventGroupSetBits(event_group_, MAIN_EVENT_WAKE_REPLY_READY);
    })) FinishActivity(activity, AudioActivityResult::Failed);
}

bool Application::PlayWakeReply(const std::string& wake_word) {
    if (connection_attempt_.Busy() || !stackchan_wake_reply_play_allowed || !stackchan_wake_reply_play_allowed() ||
        !protocol_ || AudioChannelReady()) return false;
    wake_reply::Ready ready;
    {
        // Do not hold this mutex while touching the LVGL display.
        std::lock_guard<std::mutex> admission(wake_reply_admission_mutex_);
        if (wake_reply_cache_.Busy() || !audio_service_.IsPlaybackIdle()) return false;
        ready = wake_reply_cache_.Snapshot();
        if (!ready.pcm) return false;
        auto activity = BeginActivity(AudioActivityType::WakeReply, 0, conversation_activity_);
        if (!activity) return false;
        const auto id = speech_event_.Begin(AnnouncementKind::WakeReply, esp_timer_get_time(), nullptr, activity);
        if (!id) { FinishActivity(activity, AudioActivityResult::Skipped); return false; }
        if (!audio_service_.PlayWakeReply(ready.pcm)) {
            ReleaseSpeechEvent(speech_event_.Current(), "playback_failed");
            return false;
        }
        speech_event_.Advance(id, SpeechEventPhase::Playing);
    }
    wake_word_after_announcement_ = wake_word;
    wake_word_handoff_pending_ = true;
    tts_stop_pending_ = true;
    ESP_LOGI(TAG, "[SPEECH] kind=wake_reply phase=queued managed_id=%lu transport=local text=%s",
             static_cast<unsigned long>(speech_event_.Current().activity.generation), ready.text.c_str());
    if (!SetDeviceState(kDeviceStateSpeaking)) {
        audio_service_.ResetDecoder();
        ReleaseSpeechEvent(speech_event_.Current(), "canceled_state_changed");
        wake_word_handoff_pending_ = false;
        wake_word_after_announcement_.clear();
        tts_stop_pending_ = false;
        return false;
    }
    Board::GetInstance().GetDisplay()->SetChatMessage("assistant", ready.text.c_str());
    return true;
}

void Application::BeginWakeWordInvoke(const std::string& wake_word, bool skip_popup) {
    if (low_battery_mode_.load()) return;
    if (connection_attempt_.Busy()) {
        wake_word_after_announcement_ = wake_word;
        wake_word_handoff_pending_ = true;
        return;
    }
    // Main task only: either a new idle wake or the drained local reply.
    const bool local_reply_handoff = skip_popup && GetDeviceState() == kDeviceStateSpeaking &&
        wake_word_handoff_pending_.load();
    // The encoder's PSRAM task stack (24 KiB for WakeNet) is only needed
    // when the captured wake-word audio is actually sent to the server.
#if CONFIG_SEND_WAKE_WORD_DATA
    audio_service_.EncodeWakeWord();
#endif

    // Always pass through the connecting state, even if the audio channel is
    // already opened. ContinueWakeWordInvoke() rejects any other state, so
    // skipping this transition would silently drop the wake word invocation.
    if (!SetDeviceStateInternal(kDeviceStateConnecting, local_reply_handoff)) {
        if (local_reply_handoff) SetDeviceState(kDeviceStateIdle);
        EndConversationActivity(AudioActivityResult::Failed);
        // Wake word detection was stopped by the detection itself; restore it
        // so the device does not become unresponsive to wake words.
        audio_service_.EnableWakeWordDetection(true);
        return;
    }

    if (!AudioChannelReady()) {
        // Schedule to let the state change be processed first (UI update),
        // then continue with OpenAudioChannel which may block for ~1 second
        if (!Schedule([this, wake_word, skip_popup]() { ContinueWakeWordInvoke(wake_word, skip_popup); })) {
            conversation_result_ = AudioActivityResult::Failed;
            SetDeviceState(kDeviceStateIdle);
        }
        return;
    }
    // Channel already opened, continue directly
    ContinueWakeWordInvoke(wake_word, skip_popup);
}

void Application::ContinueWakeWordInvoke(const std::string& wake_word, bool skip_popup) {
    if (low_battery_mode_.load()) return;
    // Check state again in case it was changed during scheduling
    if (GetDeviceState() != kDeviceStateConnecting) {
        return;
    }

    // Switch to performance mode before connecting to reduce latency
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);

    ConnectAudioChannel(false, [this, wake_word, skip_popup](bool opened) {
        if (GetDeviceState() != kDeviceStateConnecting) return;
        if (!opened) {
            Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
            conversation_result_ = AudioActivityResult::Failed;
            SetDeviceState(kDeviceStateIdle);
            return;
        }
        CompleteWakeWordInvoke(wake_word, skip_popup);
    });
}

void Application::CompleteWakeWordInvoke(const std::string& wake_word, bool skip_popup) {
    network_.CancelReconnect();
    ESP_LOGI(TAG, "[SPEECH] kind=conversation phase=wake_connected managed_id=%lu",
             static_cast<unsigned long>(conversation_activity_.generation));
#if CONFIG_SEND_WAKE_WORD_DATA
    // Encode and send the wake word data to the server
    while (auto packet = audio_service_.PopWakeWordPacket()) {
        stackchan::contention::MeasureSend(packet->payload.size(), [&] {
            return protocol_->SendAudio(std::move(packet));
        });
    }
    // Set the chat state to wake word detected
    protocol_->SendWakeWordDetected(wake_word);
    SetListeningMode(GetDefaultListeningMode());
#else
    // Set flag to play popup sound after state changes to listening
    // (PlaySound here would be cleared by ResetDecoder in EnableVoiceProcessing)
    play_popup_on_listening_ = !skip_popup;
    SetListeningMode(GetDefaultListeningMode());
#endif
}

void Application::HandleStateChangedEvent() {
    DeviceState new_state = state_machine_.GetState();
    clock_ticks_ = 0;
    // Any state change invalidates a pending deferred listening start;
    // the Listening case below re-arms it when needed.
    pending_listening_start_ = false;

    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();
    auto led = board.GetLed();
    led->OnStateChanged();

    switch (new_state) {
        case kDeviceStateUnknown:
        case kDeviceStateIdle:
            quiet_end_pending_ = false;
            quiet_farewell_on_listen_ = false;
            // Keep a just-raised network error visible. SetDeviceState(idle)
            // queues STATE_CHANGED after Alert(), and the idle handler would
            // otherwise wipe the status, emotion, and chat message.
            if (!HasLastErrorMessage()) {
                display->SetStatus(Lang::Strings::STANDBY);
                if (!announcement_subtitles_linger_)
                    display->ClearChatMessages();  // Keep standalone review
                display->SetEmotion(
                    "neutral");  // Then set emotion (wechat mode checks child count)
            }
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(!low_battery_mode_.load());
            if (connection_attempt_.Busy()) CancelConnecting();
            if (!connection_attempt_.Busy() && !wake_word_handoff_pending_.load() && !IsAnnouncementActive())
                EndConversationActivity(conversation_result_);
            break;
        case kDeviceStateConnecting:
            announcement_subtitles_linger_ = false;
            display->SetStatus(Lang::Strings::CONNECTING);
            display->SetEmotion("neutral");
            display->SetChatMessage("system", "");
            break;
        case kDeviceStateListening:
            display->SetStatus(Lang::Strings::LISTENING);
            display->SetEmotion("neutral");

            // Make sure the audio processor is running
            if (play_popup_on_listening_ || !audio_service_.IsAudioProcessorRunning()) {
                // For auto mode, wait for the playback queue to drain before enabling
                // voice processing. This prevents audio truncation when STOP arrives
                // late due to network jitter. Instead of blocking the main loop here,
                // defer the start until MAIN_EVENT_PLAYBACK_DRAINED arrives.
                if (listening_mode_ == kListeningModeAutoStop && !audio_service_.IsPlaybackIdle()) {
                    pending_listening_start_ = true;
                    if (SuppressConversationWakeWord(new_state, IsStandaloneSpeechActive()))
                        audio_service_.EnableWakeWordDetection(false);
                } else {
                    StartListeningAudio();
                }
            } else {
                ConfigureWakeWordForListening();
            }
            break;
        case kDeviceStateSpeaking:
            display->SetStatus(Lang::Strings::SPEAKING);
            if (speech_event_.CurrentKind() == AnnouncementKind::WakeReply) {
                audio_service_.EnableVoiceProcessing(false);
                audio_service_.EnableWakeWordDetection(false);
                break;
            }

            if (listening_mode_ != kListeningModeRealtime) {
                audio_service_.EnableVoiceProcessing(false);
            }
            if (SuppressConversationWakeWord(new_state, IsStandaloneSpeechActive())) {
                audio_service_.EnableWakeWordDetection(false);
            } else if (listening_mode_ != kListeningModeRealtime) {
                // Standalone speech keeps the existing AFE wake-word handoff.
                audio_service_.EnableWakeWordDetection(!low_battery_mode_.load() && audio_service_.IsAfeWakeWord());
            }
            break;
        case kDeviceStateNotifying:
            display->SetStatus(Lang::Strings::SPEAKING);
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(!low_battery_mode_.load() && audio_service_.IsAfeWakeWord());
            break;
        case kDeviceStateWifiConfiguring:
            audio_service_.EnableVoiceProcessing(false);
            audio_service_.EnableWakeWordDetection(false);
            break;
        default:
            // Do nothing
            break;
    }
}

void Application::ShowStartupWakeWordHint() {
    // A coalesced activation/state event can queue another idle UI cleanup.
    // Wait for it before adding the hint, or ClearChatMessages() would erase it.
    if (!pending_startup_wake_word_hint_ ||
        (xEventGroupGetBits(event_group_) & MAIN_EVENT_STATE_CHANGED)) {
        return;
    }
    auto display = Board::GetInstance().GetDisplay();
    const bool dedicated_startup = display->SupportsStartupSpeech();
    // The activation chime uses the same decoder as a spoken announcement.
    // Do not reset or preempt it. Wait briefly for its normal drain signal.
    if (dedicated_startup && is_websocket_protocol_ && !audio_service_.IsPlaybackIdle()) {
        const int64_t now_us = esp_timer_get_time();
        if (startup_hint_voice_wait_since_us_ == 0)
            startup_hint_voice_wait_since_us_ = now_us;
        if (now_us - startup_hint_voice_wait_since_us_ < 5000000) return;
        ESP_LOGW(TAG, "[STARTUP] audio still busy; showing original hint instead");
    }
    pending_startup_wake_word_hint_ = false;
    const auto state = GetDeviceState();
    const bool wake_word_running = audio_service_.IsWakeWordRunning();
    const bool has_error = HasLastErrorMessage();
    if (state != kDeviceStateIdle || has_error || !wake_word_running) {
        ESP_LOGI(TAG, "Startup wake word hint skipped (state=%d, wake word running=%d, error=%d)",
                 static_cast<int>(state), wake_word_running, has_error);
        return;
    }

    const auto wake_words = audio_service_.GetWakeWords();
    std::string words;
    for (auto it = wake_words.begin(); it != wake_words.end(); ++it) {
        if (it->empty() || std::find(wake_words.begin(), it, *it) != it) {
            continue;
        }
        if (!words.empty()) {
            words += " / ";
        }
        words += *it;
    }
    if (words.empty()) {
        ESP_LOGW(TAG, "Startup wake word hint skipped: no available wake words");
        return;
    }
    std::string message = Lang::Strings::WAKE_WORD_HINT;
    const auto placeholder = message.find("%s");
    if (placeholder == std::string::npos) {
        ESP_LOGE(TAG, "Startup wake word hint skipped: invalid message template");
        return;
    }
    message.replace(placeholder, 2, words);
    ESP_LOGI(TAG, "Startup wake word hint: %s", message.c_str());
    LogMemorySnapshot("before_startup_announcement");
    // Use the same bounded 12800 announcement API as touch wake and Web test.
    // The server owns its audio-synced captions; do not duplicate them locally.
    if (dedicated_startup && RequestAnnouncement("startup", message.c_str())) {
        ESP_LOGI(TAG, "[STARTUP] spoken announcement queued via WebSocket");
        return;
    }
    // No transport available: retain the original five-second local hint.
    // Use a separate message role only so timed removal cannot erase a newer
    // conversation subtitle.
    display->SetChatMessage(dedicated_startup ? "startup_hint" : "assistant", message.c_str());
    startup_wake_word_hint_message_ = std::move(message);
    if (startup_wake_word_hint_timer_ == nullptr) {
        esp_timer_create_args_t timer_args = {
            .callback =
                [](void* arg) {
                    auto app = static_cast<Application*>(arg);
                    xEventGroupSetBits(app->event_group_, MAIN_EVENT_STARTUP_HINT_TIMEOUT);
                },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "startup_hint",
            .skip_unhandled_events = false,
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &startup_wake_word_hint_timer_));
    }
    ESP_ERROR_CHECK(esp_timer_start_once(startup_wake_word_hint_timer_, 5000 * 1000));
}

void Application::HideStartupWakeWordHint() {
    if (startup_wake_word_hint_message_.empty()) {
        return;
    }
    // A conversation or alert may have replaced the hint while its timer was running.
    auto display = Board::GetInstance().GetDisplay();
    display->RemoveChatMessage(display->SupportsStartupSpeech() ? "startup_hint" : "assistant",
                               startup_wake_word_hint_message_.c_str());
    startup_wake_word_hint_message_.clear();
}

void Application::StartListeningAudio() {
    // Runs in the main loop, either directly from HandleStateChangedEvent or
    // deferred via MAIN_EVENT_PLAYBACK_DRAINED once the playback queue drains.
    if (GetDeviceState() != kDeviceStateListening) {
        return;
    }

    // Send the start listening command
    protocol_->SendStartListening(listening_mode_);
    if (quiet_farewell_on_listen_) RequestQuietFarewell();
    audio_service_.EnableVoiceProcessing(true);

    ConfigureWakeWordForListening();

    // Play popup sound after ResetDecoder (in EnableVoiceProcessing) has been called
    if (play_popup_on_listening_) {
        play_popup_on_listening_ = false;
        audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);
    }
}

void Application::ConfigureWakeWordForListening() {
    if (SuppressConversationWakeWord(GetDeviceState(), IsStandaloneSpeechActive())) {
        audio_service_.EnableWakeWordDetection(false);
        return;
    }
#ifdef CONFIG_WAKE_WORD_DETECTION_IN_LISTENING
    // Enable wake word detection in listening mode (configured via Kconfig)
    audio_service_.EnableWakeWordDetection(!low_battery_mode_.load() && audio_service_.IsAfeWakeWord());
#else
    // Disable wake word detection in listening mode
    audio_service_.EnableWakeWordDetection(false);
#endif
}

void Application::StartNotification(std::string audio_url, std::vector<NotifySubtitle> subtitles) {
    if (connection_attempt_.Busy() || GetDeviceState() != kDeviceStateIdle || IsAnnouncementActive() || notify_player_.IsBusy()) {
        ESP_LOGW(TAG, "Ignoring notify message while device is busy");
        return;
    }

    notification_activity_ = BeginActivity(AudioActivityType::Notification);
    if (!notification_activity_) return;
    auto& board = Board::GetInstance();
    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    audio_service_.EnableVoiceProcessing(false);
    audio_service_.EnableWakeWordDetection(!low_battery_mode_.load() && audio_service_.IsAfeWakeWord());
    audio_service_.ReleaseWakeWordResources();
    // Discard microphone audio left over from a previous conversation.
    audio_service_.DiscardSendQueue();

    if (!SetDeviceState(kDeviceStateNotifying)) {
        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
        FinishActivity(notification_activity_, AudioActivityResult::Failed);
        notification_activity_ = {};
        return;
    }

    audio_service_.ResetDecoder();
    uint32_t playback_id = ++notification_playback_id_;
    if (playback_id == 0) {
        playback_id = ++notification_playback_id_;
    }
    audio_service_.PlaySound(Lang::Sounds::OGG_POPUP);

    bool started = notify_player_.Start(
        std::move(audio_url), std::move(subtitles), playback_id,
        [this](uint32_t id, const std::string& text) {
            Schedule([this, id, text]() {
                if (GetDeviceState() == kDeviceStateNotifying && notification_playback_id_ == id) {
                    Board::GetInstance().GetDisplay()->SetChatMessage("assistant", text.c_str());
                }
            });
        },
        [this](uint32_t id, bool success) {
            Schedule([this, id, success]() { HandleNotificationFinished(id, success); });
        });

    if (!started) {
        ESP_LOGE(TAG, "Failed to start notification playback");
        StopNotification(AudioActivityResult::Failed);
    }
}

void Application::StopNotification(AudioActivityResult result) {
    notify_player_.Stop();
    audio_service_.ResetDecoder();
    auto& board = Board::GetInstance();
    board.GetDisplay()->SetChatMessage("assistant", "");
    board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
    if (GetDeviceState() == kDeviceStateNotifying) {
        SetDeviceState(kDeviceStateIdle);
    }
    FinishActivity(notification_activity_, result);
    notification_activity_ = {};
}

void Application::HandleNotificationFinished(uint32_t playback_id, bool success) {
    if (GetDeviceState() != kDeviceStateNotifying || notification_playback_id_ != playback_id) {
        return;
    }
    ESP_LOGI(TAG, "Notification playback %lu %s", static_cast<unsigned long>(playback_id),
             success ? "completed" : "failed");
    StopNotification(success ? AudioActivityResult::Completed : AudioActivityResult::Failed);
}


const Application::AnnouncementDescriptor Application::kAnnouncements[] = {
    {AnnouncementKind::Touch, "touch", false},
    {AnnouncementKind::Test, "test", false},
    {AnnouncementKind::Startup, "startup", false},
    {AnnouncementKind::Morning, "morning", false},
    {AnnouncementKind::Bedtime, "bedtime", false},
    {AnnouncementKind::WakeWord, "wake_word", false},
    {AnnouncementKind::Timer, "timer", true},
    {AnnouncementKind::Snore, "snore", true},
    {AnnouncementKind::SleepTalk, "sleep_talk", true},
    {AnnouncementKind::DreamRemark, "dream_remark", true},
    {AnnouncementKind::Monologue, "monologue", true},
    {AnnouncementKind::WeatherChange, "weather_change", true},
    {AnnouncementKind::LowBattery, "low_battery", false},
    {AnnouncementKind::DrowsyReply, "drowsy_reply", true},
    {AnnouncementKind::ConversationRemark, "conversation_remark", true},
    {AnnouncementKind::InterruptReply, "interrupt_reply", false},
    {AnnouncementKind::WakeReply, "wake_reply", false},
};

const char* Application::AnnouncementTag(AnnouncementKind kind) {
    if (kind == AnnouncementKind::MonologueTest) kind = AnnouncementKind::Monologue;
    for (const auto& entry : kAnnouncements) {
        if (entry.kind == kind) return entry.tag;
    }
    return "none";
}

const char* Application::AnnouncementLogTag(const char* server_kind) const {
    if (std::strcmp(server_kind, "monologue") != 0) return server_kind;
    const auto generation = weather_log_generation_.load();
    return (speech_event_.CurrentKind() == AnnouncementKind::WeatherChange ||
            (generation && protocol_ && protocol_->callback_generation() == generation))
        ? "weather_change" : server_kind;
}

bool Application::SetLowBatteryMode(bool active) {
    if (low_battery_mode_.exchange(active) == active) return true;
    if (active) wake_reply_cache_.Cancel();
    low_battery_prepared_.store(false);
    if (!Schedule([this, active]() {
        if (low_battery_mode_.load() != active) return;
        if (active) {
            conversation_result_ = AudioActivityResult::Canceled;
            network_.CancelReconnect();
            deferred_wake_reply_action_.store(DeferredWakeReplyAction::None);
            deferred_wake_reply_word_.clear();
            wake_word_handoff_pending_ = false;
            pending_wake_word_greeting_.clear();
            wake_word_after_announcement_.clear();
            pending_listening_start_ = false;
            audio_service_.EnableWakeWordDetection(false);
            const auto state = GetDeviceState();
            if (IsAnnouncementActive()) {
                if (protocol_ && AudioChannelReady())
                    protocol_->SendAbortSpeaking(kAbortReasonNone);
                FinishAnnouncement("canceled_low_battery");
            } else if (state == kDeviceStateSpeaking || state == kDeviceStateListening ||
                       state == kDeviceStateConnecting) {
                if (protocol_ && AudioChannelReady())
                    protocol_->SendAbortSpeaking(kAbortReasonNone);
                audio_service_.ResetDecoder();
                CloseQuietConversation();
            } else if (state == kDeviceStateNotifying) {
                StopNotification();
            }
            low_battery_prepared_.store(true);
        } else {
            if (speech_event_.CurrentKind() == AnnouncementKind::LowBattery) {
                if (protocol_ && AudioChannelReady())
                    protocol_->SendAbortSpeaking(kAbortReasonNone);
                FinishAnnouncement("canceled_external_power");
            }
            if (GetDeviceState() == kDeviceStateIdle)
                audio_service_.EnableWakeWordDetection(true);
        }
    })) {
        low_battery_mode_.store(!active);
        return false;
    }
    return true;
}

bool Application::RequestAnnouncement(const char* kind, const char* text, bool manual,
                                      SpeechEventReceipt* receipt, AudioActivityToken activity) {
    if (receipt) receipt->reset();
    std::lock_guard<std::mutex> admission(wake_reply_admission_mutex_);
    if (wake_reply_cache_.Busy()) {
        if (manual || low_battery_mode_.load()) wake_reply_cache_.Cancel();
        return false;
    }
    if (deferred_wake_reply_action_.load() != DeferredWakeReplyAction::None) return false;
    // All standalone sources share one audio-transport admission gate.
    // Never let an announcement reset a decoder while a chime, sound effect,
    // conversation, or another announcement is still playing.
    if (connection_attempt_.Busy() || !kind || !text || !text[0] || std::strlen(text) > 512 ||
        !is_websocket_protocol_ || !protocol_ ||
        GetDeviceState() != kDeviceStateIdle || notify_player_.IsBusy() ||
        !audio_service_.IsPlaybackIdle()) {
        return false;
    }

    AnnouncementKind requested = AnnouncementKind::None;
    for (const auto& entry : kAnnouncements) {
        if (std::strcmp(kind, entry.tag) == 0) {
            requested = entry.kind;
            break;
        }
    }
    if (requested == AnnouncementKind::None || requested == AnnouncementKind::WakeReply) return false;
    const bool low_battery = requested == AnnouncementKind::LowBattery;
    if (low_battery_mode_.load() != low_battery ||
        (low_battery && !low_battery_prepared_.load())) return false;
    if (requested == AnnouncementKind::Monologue && manual) {
        requested = AnnouncementKind::MonologueTest;
    }

    // The same lifecycle owns every accepted standalone event and local reply.
    if (activity) {
        if (stackchan_audio_event_holds && !stackchan_audio_event_holds(activity.type, activity.generation, kActivitySpeech)) return false;
    } else {
        const bool wake_greeting = requested == AnnouncementKind::WakeWord || requested == AnnouncementKind::InterruptReply;
        activity = BeginActivity(low_battery ? AudioActivityType::LowBattery : AudioActivityType::Greeting,
                                 0, wake_greeting ? conversation_activity_ : AudioActivityToken{});
        if (!activity) return false;
    }
    const auto id = speech_event_.Begin(requested, esp_timer_get_time(), receipt, activity);
    if (!id) {
        if (activity.external) FinishActivity(activity, AudioActivityResult::Skipped);
        return false;
    }
    if (wake_reply_cache_.Saving()) wake_reply_cache_.Cancel();
    ESP_LOGI(TAG, "[SPEECH] kind=%s phase=queued managed_id=%lu transport=ws12800 event=%lu", kind,
             static_cast<unsigned long>(activity.generation), static_cast<unsigned long>(id));

    if (!Schedule([this, id, requested, kind = std::string(kind), message = std::string(text)]() {
        if (!speech_event_.Matches(id)) return;
        if (low_battery_mode_.load() != (requested == AnnouncementKind::LowBattery)) {
            FinishAnnouncement("canceled_mode_changed", id);
            return;
        }
        if (!protocol_ || !is_websocket_protocol_ || GetDeviceState() != kDeviceStateIdle ||
            !SetDeviceState(kDeviceStateConnecting)) {
            FinishAnnouncement("canceled_state_changed", id);
            return;
        }
        speech_event_.Advance(id, SpeechEventPhase::Connecting);
        // Match the regular conversation path: wake Wi-Fi before opening the
        // socket, including standalone sleep talk and snoring.
        Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
        // Publish CONNECTING before the potentially blocking WebSocket open.
        if (!Schedule([this, id, requested, kind, message]() {
            if (!speech_event_.Matches(id)) return;
            if (low_battery_mode_.load() != (requested == AnnouncementKind::LowBattery)) {
                FinishAnnouncement("canceled_mode_changed", id);
                return;
            }
            if (!protocol_ ||
                GetDeviceState() != kDeviceStateConnecting) {
                FinishAnnouncement("canceled_state_changed", id);
                return;
            }
            LogMemorySnapshot("before_announcement_ws");
            ConnectAudioChannel(false, [this, id, requested, kind, message](bool opened) {
            if (!speech_event_.Matches(id)) return;
            if (low_battery_mode_.load() != (requested == AnnouncementKind::LowBattery)) {
                FinishAnnouncement("canceled_mode_changed", id);
                return;
            }
            if (GetDeviceState() != kDeviceStateConnecting) {
                FinishAnnouncement("canceled_state_changed", id);
                return;
            }
            if (opened) {
                speech_event_.BindTransport(id, protocol_->connection_generation());
                weather_log_generation_.store(requested == AnnouncementKind::WeatherChange
                    ? protocol_->connection_generation() : 0);
            }
            if (!opened || !protocol_->SendAnnouncement(
                    requested == AnnouncementKind::WeatherChange ? "monologue" : kind, message)) {
                LogMemorySnapshot("announcement_ws_failed");
                ESP_LOGW(TAG, "[SPEECH] kind=%s phase=send_failed managed_id=%lu transport=ws12800", kind.c_str(),
                         static_cast<unsigned long>(speech_event_.Current().activity.generation));
                FinishAnnouncement("send_failed", id);
                return;
            }
            LogMemorySnapshot("announcement_ws_sent");
            ESP_LOGI(TAG, "[SPEECH] kind=%s phase=sent managed_id=%lu transport=ws12800 session=%s",
                     kind.c_str(), static_cast<unsigned long>(speech_event_.Current().activity.generation),
                     protocol_->session_id().c_str());
            });
        })) FinishAnnouncement("queue_failed", id);
    })) {
        const auto event = speech_event_.Current();
        if (event.id == id) ReleaseSpeechEvent(event, "queue_failed");
        return false;
    }
    return true;
}

void Application::ReleaseSpeechEvent(const SpeechEventSlot<AnnouncementKind>::Snapshot& event,
                                     const char* result, bool return_idle) {
    const auto outcome = std::strcmp(result, "completed") == 0 ? SpeechEventResult::Completed :
        std::strcmp(result, "timeout") == 0 ? SpeechEventResult::TimedOut :
        std::strncmp(result, "canceled", 8) == 0 ? SpeechEventResult::Canceled :
        std::strncmp(result, "skipped", 7) == 0 ? SpeechEventResult::Skipped : SpeechEventResult::Failed;
    if (!speech_event_.Matches(event.id)) return;
    ESP_LOGI(TAG, "[SPEECH] kind=%s phase=%s managed_id=%lu transport=%s event=%lu",
             AnnouncementTag(event.kind), outcome == SpeechEventResult::Completed ? "playback_completed" : result,
             static_cast<unsigned long>(event.activity.generation),
             event.kind == AnnouncementKind::WakeReply ? "local" : "ws12800",
             static_cast<unsigned long>(event.id));
    if (return_idle && (GetDeviceState() == kDeviceStateConnecting || GetDeviceState() == kDeviceStateSpeaking))
        SetDeviceState(kDeviceStateIdle);
    // End only the exact activity associated with this accepted speech slot.
    // Physical decoder/transport cleanup has already completed here.
    FinishActivity(event.activity, static_cast<AudioActivityResult>(static_cast<uint8_t>(outcome) - 1));
    speech_event_.End(event.id, outcome);
}

void Application::FinishAnnouncement(const char* result, uint32_t expected_id) {
    const auto event = speech_event_.Current();
    if (!event.id || (expected_id && event.id != expected_id)) return;
    if (connection_attempt_.Busy() && event.phase == SpeechEventPhase::Connecting) {
        if (connection_speech_finish_.empty()) connection_speech_finish_ = result;
        CancelConnecting();
        return;
    }
    // An accepted but not started event has acquired no audio/transport.
    // Releasing it must not alter a different conversation or notification.
    if (event.phase == SpeechEventPhase::Queued) {
        ReleaseSpeechEvent(event, std::strcmp(result, "completed") == 0 ? "no_audio" : result);
        return;
    }
    const bool local = event.kind == AnnouncementKind::WakeReply;
    if (!local && std::strcmp(result, "completed") == 0 &&
        (aborted_ || (event.phase != SpeechEventPhase::Playing && event.phase != SpeechEventPhase::Draining) ||
         audio_service_.GetPlaybackDiagnostics().output == 0))
        result = aborted_ ? "canceled" : "no_audio";
    const bool completed = std::strcmp(result, "completed") == 0;
    if (!local) {
        normal_tts_generation_ = 0;
        tts_remark_session_.clear();
        ReportTtsDiagnostics(result, true);
    }
    tts_stop_pending_ = false;
    announcement_subtitles_linger_ = true;
    if (!local && protocol_) CloseAudioChannel();
    ClearPendingTtsAudio();
    if (!completed) audio_service_.ResetDecoder();
    if (!local) Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
    // Keep ownership until both transport cleanup and standby transition
    // have finished. The local wake reply connects directly, without IDLE.
    ReleaseSpeechEvent(event, result, !local);
    if (local) {
        const bool handoff = completed && wake_word_handoff_pending_.load() &&
            !low_battery_mode_.load() && GetDeviceState() == kDeviceStateSpeaking && protocol_;
        if (handoff) {
            auto word = std::move(wake_word_after_announcement_);
            wake_word_after_announcement_.clear();
            ESP_LOGI(TAG, "[SPEECH] kind=wake_reply phase=handoff_to_listening managed_id=%lu",
                     static_cast<unsigned long>(event.activity.generation));
            BeginWakeWordInvoke(word, true);
        } else {
            wake_word_after_announcement_.clear();
            if (GetDeviceState() != kDeviceStateIdle) SetDeviceState(kDeviceStateIdle);
        }
        wake_word_handoff_pending_ = false;
        return;
    }
    // Server greetings still use their existing clock-tick wake handoff.
}

uint8_t Application::ActiveSleepAnnouncement() const {
    if (GetDeviceState() != kDeviceStateSpeaking) return 0;
    const auto kind = speech_event_.CurrentKind();
    return kind == AnnouncementKind::Snore ? 1 :
           kind == AnnouncementKind::SleepTalk ? 2 : 0;
}

bool Application::IsQuietBackground(AnnouncementKind kind) {
    for (const auto& entry : kAnnouncements) {
        if (entry.kind == kind) return entry.quiet_background;
    }
    return false;
}

void Application::CloseQuietConversation() {
    quiet_end_pending_ = false;
    network_.CancelReconnect();
    pending_listening_start_ = false;
    ESP_LOGI(TAG, "[QUIET] current conversation ended");
    if (protocol_) CloseAudioChannel();
    SetDeviceState(kDeviceStateIdle);
}

void Application::FinishConversationPlayback() {
    if (!IsAnnouncementActive() && !aborted_ && !tts_remark_session_.empty() &&
        audio_service_.GetPlaybackDiagnostics().output > 0) {
        std::lock_guard<std::mutex> lock(conversation_remark_mutex_);
        conversation_remark_.ConfirmPlayback(std::move(tts_remark_session_));
        ESP_LOGI(TAG, "[SPEECH] kind=conversation phase=remark_eligible");
    }
    tts_remark_session_.clear();
    normal_tts_generation_ = 0;
    ReportTtsDiagnostics("playback_drained", true);
    if (quiet_end_pending_) {
        CloseQuietConversation();
    } else {
        const bool notify_realtime = is_websocket_protocol_ && protocol_ &&
                                     listening_mode_ == kListeningModeRealtime &&
                                     audio_service_.IsAudioProcessorRunning();
        if (SetDeviceState(listening_mode_ == kListeningModeManualStop
                               ? kDeviceStateIdle : kDeviceStateListening) &&
            notify_realtime && AudioChannelReady()) {
            // The active realtime processor bypasses StartListeningAudio()
            // on entry to Listening, so acknowledge playback without resetting it.
            protocol_->SendStartListening(listening_mode_);
        }
    }
}

void Application::RequestQuietFarewell() {
    quiet_farewell_on_listen_ = false;
    if (!is_websocket_protocol_ || !protocol_ || !AudioChannelReady()) return;
    // The existing conversation socket owns the farewell and its playback boundary.
    // This is not a standalone speech event and never opens a second socket.
    if (protocol_->SendAnnouncement("quiet_farewell", "scheduled"))
        ESP_LOGI(TAG, "[QUIET] scheduled farewell requested");
    else
        ESP_LOGW(TAG, "[QUIET] scheduled farewell request failed; keep current conversation");
}

void Application::QuietModeStarted(bool voice_command) {
    Schedule([this, voice_command]() {
        const auto kind = speech_event_.CurrentKind();
        if (IsQuietBackground(kind)) {
            if (protocol_ && AudioChannelReady())
                protocol_->SendAbortSpeaking(kAbortReasonNone);
            FinishAnnouncement("canceled_quiet");
            return;
        }
        const auto state = GetDeviceState();
        if (!voice_command && is_websocket_protocol_) {
            if (kind == AnnouncementKind::WakeReply ||
                (kind == AnnouncementKind::None && state == kDeviceStateConnecting)) {
                quiet_farewell_on_listen_ = true;
            } else if (kind == AnnouncementKind::None &&
                       (state == kDeviceStateSpeaking || state == kDeviceStateListening)) {
                RequestQuietFarewell();
            } else if (state == kDeviceStateIdle) {
                network_.CancelReconnect();
            }
            return;
        }
        if (kind != AnnouncementKind::None) return;
        if (state == kDeviceStateSpeaking || (voice_command && state == kDeviceStateListening)) {
            quiet_end_pending_ = true;
            ESP_LOGI(TAG, "[QUIET] end conversation after playback");
        } else if (state == kDeviceStateListening || state == kDeviceStateConnecting) {
            CloseQuietConversation();
        } else if (state == kDeviceStateIdle) {
            network_.CancelReconnect();
        }
    });
}

bool Application::CancelAnnouncement(const SpeechEventReceipt& receipt) {
    const uint32_t id = speech_event_.IdForReceipt(receipt);
    if (!id) return SpeechResult(receipt) != SpeechEventResult::Pending;
    return Schedule([this, id]() {
        const auto event = speech_event_.Current();
        if (event.id != id || event.kind == AnnouncementKind::WakeReply) return;
        if (event.phase != SpeechEventPhase::Queued && protocol_ && AudioChannelReady())
            protocol_->SendAbortSpeaking(kAbortReasonNone);
        FinishAnnouncement("canceled", id);
    });
}

void Application::CancelSleepAnnouncement() {
    // Invoked by StackChan from its UI task. Only sleep sounds can be
    // interrupted; never reset normal microphone conversations or greetings.
    const auto event = speech_event_.Current();
    if (event.kind != AnnouncementKind::Snore && event.kind != AnnouncementKind::SleepTalk) return;
    Schedule([this, id = event.id]() {
        if (!speech_event_.Matches(id)) return;
        if (protocol_ && AudioChannelReady())
            protocol_->SendAbortSpeaking(kAbortReasonNone);
        FinishAnnouncement("canceled", id);
    });
}

bool Application::Schedule(std::function<void()>&& callback) {
    return ScheduleMainTask(std::move(callback), false);
}

void Application::ReportPlaybackQueueOverflow() {
    playback_queue_overflow_.store(true);
    SetLastErrorMessage("Playback control queue full");
    xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
}

bool Application::ScheduleMainTask(std::function<void()>&& callback, bool playback_transition) {
    return EnqueueMainTask({std::move(callback)}, playback_transition);
}

void Application::SchedulePlaybackProgress(uint32_t generation, uint32_t played_ms) {
    EnqueueMainTask({{}, generation, played_ms, true}, false);
}

bool Application::EnqueueMainTask(MainTask task, bool playback_transition) {
    bool queued;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        queued = main_task_queue::Append(main_tasks_, std::move(task), playback_transition);
    }
    if (!queued) {
        const uint32_t dropped = dropped_main_tasks_.fetch_add(1) + 1;
        if (dropped == 1 || dropped % 32 == 0) {
            ESP_LOGE(TAG, "Main task queue full; dropped callback (total=%lu)",
                     static_cast<unsigned long>(dropped));
        }
        return false;
    }
    xEventGroupSetBits(event_group_, MAIN_EVENT_SCHEDULE);
    return true;
}

std::string Application::LastErrorMessage() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return last_error_message_;
}

bool Application::HasLastErrorMessage() const {
    std::lock_guard<std::mutex> lock(error_mutex_);
    return !last_error_message_.empty();
}

void Application::SetLastErrorMessage(const std::string& message) {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_message_ = message;
}

void Application::ClearLastErrorMessage() {
    std::lock_guard<std::mutex> lock(error_mutex_);
    last_error_message_.clear();
}

void Application::PrepareTtsStart() {
    ReportTtsDiagnostics("replaced", true);
    std::lock_guard<std::mutex> lock(pending_tts_audio_mutex_);
    pending_tts_audio_.clear();
    tts_start_pending_ = true;
    audio_service_.BeginPlaybackDiagnostics();
    tts_diag_ = {};
    tts_diag_.active = true;
    tts_diag_.started_us = esp_timer_get_time();
}

void Application::HandleIncomingTtsAudio(std::unique_ptr<AudioStreamPacket> packet) {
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
        if (GetDeviceState() == kDeviceStateSpeaking) {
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

void Application::ActivateTtsPlayback() {
    std::unique_lock<std::mutex> lock(pending_tts_audio_mutex_);
    if (speech_event_.CurrentKind() == AnnouncementKind::WakeReply) {
        tts_start_pending_ = false;
        pending_tts_audio_.clear();
        return;
    }
    if (GetDeviceState() != kDeviceStateSpeaking) {
        if (!SetDeviceState(kDeviceStateSpeaking)) {
            tts_start_pending_ = false;
            tts_diag_.dropped += pending_tts_audio_.size();
            pending_tts_audio_.clear();
            lock.unlock();
            ReportTtsDiagnostics("state_rejected", true);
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

void Application::ClearPendingTtsAudio() {
    std::lock_guard<std::mutex> lock(pending_tts_audio_mutex_);
    tts_start_pending_ = false;
    pending_tts_audio_.clear();
}

void Application::ReportTtsDiagnostics(const char* phase, bool finish) {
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
    ESP_LOGI(TAG, "[TTS_DIAG] phase=%s elapsed=%lu rx=%u accepted=%u drop=%u outside=%u pending=%u/%u rx_idle=%lu gap=%u cb_us=%u lock_us=%u",
             phase, (unsigned long)((now-rx.started_us)/1000), (unsigned)rx.received,
             (unsigned)rx.accepted, (unsigned)rx.dropped, (unsigned)rx.outside_state,
             pending, (unsigned)rx.pending_peak,
             (unsigned long)((now-(rx.last_rx_us ? rx.last_rx_us : rx.started_us))/1000),
             (unsigned)rx.rx_gap_max_ms, (unsigned)rx.callback_max_us, (unsigned)rx.lock_max_us);
    ESP_LOGI(TAG, "[TTS_PCM_DIAG] phase=%s decoded=%u fail=%u stale=%u output=%u idle=%lu decode_us=%u output_us=%u gap=%u dq=%u pq=%u busy=%u/%u",
             phase, (unsigned)playback.decoded, (unsigned)playback.decode_failed,
             (unsigned)playback.decode_stale, (unsigned)playback.output,
             (unsigned long)((now-(playback.last_output_us ? playback.last_output_us : rx.started_us))/1000),
             (unsigned)playback.decode_max_us, (unsigned)playback.output_max_us,
             (unsigned)playback.output_gap_max_ms, (unsigned)playback.decode_queued,
             (unsigned)playback.pcm_queued, (unsigned)playback.decoding, (unsigned)playback.outputting);
}

void Application::AbortSpeaking(AbortReason reason) {
    const auto event = speech_event_.Current();
    if (event.id) {
        Schedule([this, id = event.id, reason]() {
            if (!speech_event_.Matches(id)) return;
            if (protocol_ && AudioChannelReady()) protocol_->SendAbortSpeaking(reason);
            FinishAnnouncement("canceled", id);
        });
        return;
    }
    normal_tts_generation_ = 0;
    tts_remark_session_.clear();
    ClearConversationRemark();
    ReportTtsDiagnostics("abort", true);
    ESP_LOGI(TAG, "Abort speaking");
    aborted_ = true;
    if (protocol_ && !connection_attempt_.Busy()) {
        protocol_->SendAbortSpeaking(reason);
    }
}

void Application::SetListeningMode(ListeningMode mode) {
    listening_mode_ = mode;
    SetDeviceState(kDeviceStateListening);
}

ListeningMode Application::GetDefaultListeningMode() const {
    return aec_mode_ == kAecOff ? kListeningModeAutoStop : kListeningModeRealtime;
}

void Application::Reboot() {
    if (connection_attempt_.Busy()) {
        // Do not destroy a protocol while its connection worker still owns it.
        Schedule([this]() {
            if (!connection_attempt_.Busy()) { Reboot(); return; }
            connection_reboot_pending_ = true;
            CancelConnecting();
        });
        return;
    }
    ESP_LOGI(TAG, "Rebooting...");
    if (GetDeviceState() == kDeviceStateNotifying) {
        StopNotification();
    }
    // Disconnect the audio channel
    if (protocol_ && AudioChannelReady()) {
        CloseAudioChannel();
    }
    protocol_.reset();
    audio_service_.Stop();

    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

bool Application::UpgradeFirmware(const std::string& url, const std::string& version) {
#if CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
    (void)url;
    (void)version;
    ESP_LOGW(TAG, "Firmware download is disabled on StackChan");
    return false;
#else
    auto& board = Board::GetInstance();
    auto display = board.GetDisplay();

    std::string upgrade_url = url;
    std::string version_info = version.empty() ? "(Manual upgrade)" : version;

    if (GetDeviceState() == kDeviceStateNotifying) {
        StopNotification();
    }

    // Close audio channel if it's open
    if (protocol_ && AudioChannelReady()) {
        ESP_LOGI(TAG, "Closing audio channel before firmware upgrade");
        CloseAudioChannel();
    }
    ESP_LOGI(TAG, "Starting firmware upgrade from URL: %s", upgrade_url.c_str());

    Alert(Lang::Strings::OTA_UPGRADE, Lang::Strings::UPGRADING, "download",
          Lang::Sounds::OGG_UPGRADE);
    vTaskDelay(pdMS_TO_TICKS(3000));

    SetDeviceState(kDeviceStateUpgrading);

    std::string message = std::string(Lang::Strings::NEW_VERSION) + version_info;
    display->SetChatMessage("system", message.c_str());

    board.SetPowerSaveLevel(PowerSaveLevel::PERFORMANCE);
    audio_service_.Stop();
    vTaskDelay(pdMS_TO_TICKS(1000));

    bool upgrade_success = Ota::Upgrade(upgrade_url, [this, display](int progress, size_t speed) {
        char buffer[32];
        snprintf(buffer, sizeof(buffer), "%d%% %uKB/s", progress, speed / 1024);
        Schedule([display, message = std::string(buffer)]() {
            display->SetChatMessage("system", message.c_str());
        });
    });

    if (!upgrade_success) {
        // Upgrade failed, restart audio service and continue running
        ESP_LOGE(TAG,
                 "Firmware upgrade failed, restarting audio service and continuing operation...");
        if (!audio_service_.Start()) {
            ESP_LOGE(TAG, "Could not restart audio service after the firmware upgrade failed");
        }
        board.SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);  // Restore power save level
        Alert(Lang::Strings::ERROR, Lang::Strings::UPGRADE_FAILED, "cancel",
              Lang::Sounds::OGG_EXCLAMATION);
        vTaskDelay(pdMS_TO_TICKS(3000));
        return false;
    } else {
        // Upgrade success, reboot immediately
        ESP_LOGI(TAG, "Firmware upgrade successful, rebooting...");
        display->SetChatMessage("system", "Upgrade successful, rebooting...");
        vTaskDelay(pdMS_TO_TICKS(1000));  // Brief pause to show message
        Reboot();
        return true;
    }
#endif
}

void Application::WakeWordInvoke(const std::string& wake_word) {
    if (low_battery_mode_.load()) return;
    if (!protocol_) {
        return;
    }

    auto state = GetDeviceState();

    if (state == kDeviceStateIdle) {
        // May be called from outside the main task (e.g. board button
        // callbacks), so schedule the invocation instead of running it here
        Schedule([this, wake_word]() {
            if (GetDeviceState() == kDeviceStateIdle) {
                if (DeferForWakeReply(DeferredWakeReplyAction::Invoke)) {
                    deferred_wake_reply_word_ = wake_word;
                    return;
                }
                BeginWakeWordInvoke(wake_word);
            }
        });
    } else if (state == kDeviceStateNotifying) {
        Schedule([this, wake_word]() {
            if (GetDeviceState() == kDeviceStateNotifying) {
                StopNotification();
                BeginWakeWordInvoke(wake_word);
            }
        });
    } else if (state == kDeviceStateSpeaking) {
        Schedule([this]() { AbortSpeaking(kAbortReasonNone); });
    } else if (state == kDeviceStateListening) {
        Schedule([this]() {
            if (protocol_) {
                CloseAudioChannel();
            }
        });
    }
}

bool Application::CanEnterSleepMode() {
    if (connection_attempt_.Busy() || wake_reply_cache_.Busy() || wake_reply_cache_.Saving()) return false;
    if (GetDeviceState() != kDeviceStateIdle) {
        return false;
    }

    if (protocol_ && AudioChannelReady()) {
        return false;
    }

    if (!audio_service_.IsIdle()) {
        return false;
    }

    // Now it is safe to enter sleep mode
    return true;
}

void Application::RegisterMcpBroadcastCallback(std::function<void(const std::string&)> callback) {
    mcp_broadcast_callback_ = std::move(callback);
}

void Application::SendMcpMessage(const std::string& payload) {
    // Always schedule to run in main task for thread safety
    Schedule([this, payload]() {
        if (protocol_ && (!connection_attempt_.Busy() || (!connection_attempt_.Canceling() && protocol_->IsAudioChannelOpened()))) {
            protocol_->SendMcpMessage(payload);
        }
        if (mcp_broadcast_callback_) {
            mcp_broadcast_callback_(payload);
        }
    });
}

void Application::SetAecMode(AecMode mode) {
    aec_mode_ = mode;
    Schedule([this]() {
        auto& board = Board::GetInstance();
        auto display = board.GetDisplay();
        switch (aec_mode_) {
            case kAecOff:
                audio_service_.EnableDeviceAec(false);
                display->ShowNotification(Lang::Strings::RTC_MODE_OFF);
                break;
            case kAecOnServerSide:
                audio_service_.EnableDeviceAec(false);
                display->ShowNotification(Lang::Strings::RTC_MODE_ON);
                break;
            case kAecOnDeviceSide:
                audio_service_.EnableDeviceAec(true);
                display->ShowNotification(Lang::Strings::RTC_MODE_ON);
                break;
        }

        // If the AEC mode is changed, close the audio channel
        if (protocol_ && (connection_attempt_.Busy() || AudioChannelReady())) {
            if (IsAnnouncementActive() && connection_attempt_.Busy()) FinishAnnouncement("canceled_aec_changed");
            else CloseAudioChannel();
        }
    });
}

void Application::PlaySound(const std::string_view& sound) { audio_service_.PlaySound(sound); }

void Application::ResetProtocol() {
    Schedule([this]() { ResetProtocolOnMain(); });
}

void Application::ResetProtocolOnMain() {
    if (connection_attempt_.Busy()) {
        connection_reset_pending_ = true;
        if (IsAnnouncementActive()) FinishAnnouncement("canceled_protocol_reset");
        else CancelConnecting();
        return;
    }
    if (GetDeviceState() == kDeviceStateNotifying) StopNotification();
    if (IsAnnouncementActive()) FinishAnnouncement("canceled_protocol_reset");
    else if (protocol_ && AudioChannelReady()) CloseAudioChannel();
    network_.CancelReconnect();
    is_websocket_protocol_ = false;
    protocol_.reset();
}

bool Application::AudioChannelReady() const {
    return !connection_attempt_.Busy() && protocol_ && protocol_->IsAudioChannelOpened();
}

void Application::CancelConnecting() {
    if (!connection_attempt_.Busy()) return;
    connection_attempt_.Cancel();
    if (protocol_ && is_websocket_protocol_)
        static_cast<WebsocketProtocol*>(protocol_.get())->WakeOpenWait();
}

void Application::CloseAudioChannel(bool send_goodbye) {
    if (connection_attempt_.Busy()) {
        CancelConnecting();
        return;
    }
    if (protocol_) protocol_->CloseAudioChannel(send_goodbye);
}

void Application::ConnectAudioChannel(bool reconnect, ConnectionAttempt::Continuation continuation) {
    if (!protocol_) { continuation(false); return; }
    if (connection_attempt_.Busy()) {
        ESP_LOGW(TAG, "[WS_CONNECT] duplicate connection request ignored");
        return;
    }
    if (!reconnect && AudioChannelReady()) { continuation(true); return; }
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
    if (is_websocket_protocol_) {
        connection_reconnect_ = reconnect;
        if (!connection_attempt_.Begin(std::move(continuation))) return;
        // Settings/headers may read NVS. Keep this short-lived worker on an
        // internal stack; do not move flash-accessing code into PSRAM.
        const auto created = xTaskCreate([](void* arg) {
            auto* app = static_cast<Application*>(arg);
            auto* ws = static_cast<WebsocketProtocol*>(app->protocol_.get());
            const bool opened = ws->OpenCancelable(!app->connection_reconnect_, app->connection_attempt_.CancelFlag());
            app->connection_attempt_.Publish(opened);
            xEventGroupSetBits(app->event_group_, MAIN_EVENT_CONNECTION_DONE);
            vTaskDelete(nullptr);
        }, "ws_connect", 8192, this, 3, nullptr);
        if (created != pdPASS) {
            ESP_LOGE(TAG, "[WS_CONNECT] worker allocation failed");
            connection_attempt_.Publish(false);
            xEventGroupSetBits(event_group_, MAIN_EVENT_CONNECTION_DONE);
        }
        return;
    }
#endif
    // Keep the established MQTT and other boards' synchronous behavior.
    const bool opened = reconnect && is_websocket_protocol_
        ? static_cast<WebsocketProtocol*>(protocol_.get())->ReconnectAudioChannel()
        : protocol_->OpenAudioChannel();
    continuation(opened);
}

void Application::HandleConnectionDone() {
    ConnectionAttempt::Completion result;
    if (!connection_attempt_.Take(result)) return;
    const bool reboot = std::exchange(connection_reboot_pending_, false);
    const bool reset = std::exchange(connection_reset_pending_, false);
    const auto speech_finish = std::exchange(connection_speech_finish_, std::string{});
    const bool canceled = result.canceled || reset || reboot || !speech_finish.empty() ||
                          GetDeviceState() != kDeviceStateConnecting;
    const bool opened = !canceled && result.opened && AudioChannelReady();
    ESP_LOGI(TAG, "[WS_CONNECT] phase=finished opened=%d canceled=%d", opened, canceled);
    if (canceled) {
        CloseAudioChannel(false);
        if (IsAnnouncementActive()) {
            FinishAnnouncement(speech_finish.empty() ? "canceled_connection" : speech_finish.c_str());
        } else {
            if (conversation_result_ == AudioActivityResult::Completed)
                conversation_result_ = AudioActivityResult::Canceled;
            Board::GetInstance().SetPowerSaveLevel(PowerSaveLevel::LOW_POWER);
            if (GetDeviceState() == kDeviceStateConnecting) SetDeviceState(kDeviceStateIdle);
            else if (GetDeviceState() == kDeviceStateIdle && !wake_word_handoff_pending_)
                EndConversationActivity(conversation_result_);
        }
    } else {
        result.continuation(opened);
        if (!opened && !result.error.empty()) {
            SetLastErrorMessage(result.error);
            xEventGroupSetBits(event_group_, MAIN_EVENT_ERROR);
        }
    }
    if (reset) ResetProtocolOnMain();
    if (reboot) Reboot();
}

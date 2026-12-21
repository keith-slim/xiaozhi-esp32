#include "audio_service.h"
#include "contention_trace.h"
#include "board.h"
#include "opus_stream_format.h"
#include "opus_frame_decoder.h"
#include "task_memory.h"
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
#include "audio_signal_stats.h"
#endif
#include <esp_log.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cstring>

#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
// Optional Stage1 display hook: the same PCM energy already used for subtitle
// phrase boundaries drives lip sync. No extra audio scan or playback task.
extern "C" void stackchan_speech_pcm_average(uint32_t average) __attribute__((weak));
#endif

#define RATE_CVT_CFG(_src_rate, _dest_rate, _channel)                                        \
    (esp_ae_rate_cvt_cfg_t) {                                                                \
        .src_rate = (uint32_t)(_src_rate), .dest_rate = (uint32_t)(_dest_rate),              \
        .channel = (uint8_t)(_channel), .bits_per_sample = ESP_AUDIO_BIT16, .complexity = 2, \
        .perf_type = ESP_AE_RATE_CVT_PERF_TYPE_SPEED,                                        \
    }

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31
#include "engines/afe_audio_engine.h"
#else
#include "engines/lite_audio_engine.h"
#endif

#define TAG "AudioService"

#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
static void LogAudioSignal(const char* stage, AudioSignalStats& stats) {
    if (stats.Frames() == 0) return;
    ESP_LOGI(TAG, "[PCM_DIAG] stage=%s frames=%lu rms=%lu peak=%lu zero=%lu repeat_hash=%lu",
             stage, static_cast<unsigned long>(stats.Frames()),
             static_cast<unsigned long>(stats.Rms()), static_cast<unsigned long>(stats.Peak()),
             static_cast<unsigned long>(stats.ZeroFrames()),
             static_cast<unsigned long>(stats.RepeatHashFrames()));
    stats.Reset();
}
#endif

static void LogAudioMemory(const char* stage) {
    ESP_LOGI(TAG, "[MEM_DIAG] %s internal=%u largest=%u psram=%u", stage,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
}

AudioService::AudioService() { event_group_ = xEventGroupCreate(); }

AudioService::~AudioService() {
    if (event_group_ != nullptr) {
        vEventGroupDelete(event_group_);
    }
    if (opus_encoder_ != nullptr) {
        esp_opus_enc_close(opus_encoder_);
    }
    if (opus_decoder_ != nullptr) {
        esp_opus_dec_close(opus_decoder_);
    }
    if (input_resampler_ != nullptr) {
        esp_ae_rate_cvt_close(input_resampler_);
    }
    if (output_resampler_ != nullptr) {
        esp_ae_rate_cvt_close(output_resampler_);
    }
#if defined(CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X)
    if (physical_mic_resampler_) esp_ae_rate_cvt_close(physical_mic_resampler_);
#endif
}

void AudioService::Initialize(AudioCodec* codec) {
    codec_ = codec;
    LogAudioMemory("before_codec_start");
    codec_->Start();
    LogAudioMemory("after_codec_start");

    auto ret = OpenOpusFrameDecoder(codec->output_sample_rate(), OPUS_FRAME_DURATION_MS, &opus_decoder_);
    if (opus_decoder_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create audio decoder, error code: %d", ret);
    } else {
        decoder_sample_rate_ = codec->output_sample_rate();
        decoder_duration_ms_ = OPUS_FRAME_DURATION_MS;
        decoder_frame_size_ = decoder_sample_rate_ / 1000 * OPUS_FRAME_DURATION_MS;
    }
    LogAudioMemory("after_opus_decoder");
    esp_opus_enc_config_t opus_enc_cfg = AS_OPUS_ENC_CONFIG();
    ret = esp_opus_enc_open(&opus_enc_cfg, sizeof(esp_opus_enc_config_t), &opus_encoder_);
    if (opus_encoder_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create audio encoder, error code: %d", ret);
    } else {
        encoder_sample_rate_ = 16000;
        encoder_duration_ms_ = OPUS_FRAME_DURATION_MS;
        esp_opus_enc_get_frame_size(opus_encoder_, &encoder_frame_size_, &encoder_outbuf_size_);
        encoder_frame_size_ = encoder_frame_size_ / sizeof(int16_t);
    }

    LogAudioMemory("after_opus_encoder");
    if (codec->input_sample_rate() != 16000) {
        esp_ae_rate_cvt_cfg_t input_resampler_cfg = RATE_CVT_CFG(
            codec->input_sample_rate(), ESP_AUDIO_SAMPLE_RATE_16K, codec->input_channels());
        auto resampler_ret = esp_ae_rate_cvt_open(&input_resampler_cfg, &input_resampler_);
        if (input_resampler_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create input resampler, error code: %d", resampler_ret);
        }
#if defined(CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X)
        // MM needs its own filter history. The existing MR converter is
        // still reserved for AFE/wake-word/AEC.
        auto mic_cfg = RATE_CVT_CFG(codec->input_sample_rate(), ESP_AUDIO_SAMPLE_RATE_16K, 2);
        const auto mic_ret = esp_ae_rate_cvt_open(&mic_cfg, &physical_mic_resampler_);
        if (mic_ret != ESP_AE_ERR_OK)
            ESP_LOGE(TAG, "Failed to create physical microphone resampler: %d", mic_ret);
#endif
    }

#if CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31
    audio_engine_ = std::make_unique<AfeAudioEngine>();
#else
    audio_engine_ = std::make_unique<LiteAudioEngine>();
#endif
    audio_engine_->SetOutputBufferProvider([this]() { return encode_pcm_recycler_.Take(); });
    audio_engine_->OnOutput([this](std::vector<int16_t>&& data) {
        PushTaskToEncodeQueue(kAudioTaskTypeEncodeToSendQueue, std::move(data));
    });
    audio_engine_->OnVadStateChange([this](bool speaking) {
        voice_detected_ = speaking;
        if (callbacks_.on_vad_change) {
            callbacks_.on_vad_change(speaking);
        }
    });
    audio_engine_->OnWakeWordDetected([this](const std::string& wake_word) {
        xEventGroupClearBits(event_group_, AS_EVENT_WAKE_WORD_RUNNING);
        if (callbacks_.on_wake_word_detected) {
            callbacks_.on_wake_word_detected(wake_word);
        }
    });

    esp_timer_create_args_t audio_power_timer_args = {
        .callback =
            [](void* arg) {
                AudioService* audio_service = (AudioService*)arg;
                audio_service->CheckAndUpdateAudioPowerState();
            },
        .arg = this,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "audio_power_timer",
        .skip_unhandled_events = true,
    };
    esp_timer_create(&audio_power_timer_args, &audio_power_timer_);
}

bool AudioService::Start() {
    service_stopped_.store(false);
    xEventGroupClearBits(event_group_, AS_EVENT_AUDIO_TESTING_RUNNING | AS_EVENT_WAKE_WORD_RUNNING |
                                           AS_EVENT_AUDIO_PROCESSOR_RUNNING |
                                           AS_EVENT_AUDIO_INPUT_STOP_REQUEST);

    esp_timer_start_periodic(audio_power_timer_, 1000000);

    BaseType_t input_task_result = pdFAIL;
    BaseType_t output_task_result = pdFAIL;

#if CONFIG_USE_AUDIO_PROCESSOR
    /* Start the audio input task */
    input_task_result = xTaskCreatePinnedToCore(
        [](void* arg) {
            AudioService* audio_service = (AudioService*)arg;
            audio_service->AudioInputTask();
            vTaskDelete(NULL);
        },
        "audio_input", 2048 * 3, this, 8, &audio_input_task_handle_, 0);

    /* Start the audio output task */
    output_task_result = xTaskCreate(
        [](void* arg) {
            AudioService* audio_service = (AudioService*)arg;
            audio_service->AudioOutputTask();
            vTaskDelete(NULL);
        },
        "audio_output", 2048 * 2, this, 4, &audio_output_task_handle_);
#else
    /* Start the audio input task */
    input_task_result = xTaskCreate(
        [](void* arg) {
            AudioService* audio_service = (AudioService*)arg;
            audio_service->AudioInputTask();
            vTaskDelete(NULL);
        },
        "audio_input", 2048 * 2, this, 8, &audio_input_task_handle_);

    /* Start the audio output task */
    output_task_result = xTaskCreate(
        [](void* arg) {
            AudioService* audio_service = (AudioService*)arg;
            audio_service->AudioOutputTask();
            vTaskDelete(NULL);
        },
        "audio_output", 2048, this, 4, &audio_output_task_handle_);
#endif

    if (input_task_result != pdPASS) {
        audio_input_task_handle_ = nullptr;
        ESP_LOGE(TAG, "Audio input task creation failed");
    }
    if (output_task_result != pdPASS) {
        audio_output_task_handle_ = nullptr;
        ESP_LOGE(TAG, "Audio output task creation failed");
    }
    if (input_task_result != pdPASS || output_task_result != pdPASS) {
        ESP_LOGE(TAG, "Audio service startup aborted because a required task is unavailable");
        Stop();
        return false;
    }

    LogAudioMemory("before_opus_task");
    // Keep the original 24 KiB: actual listening traffic overflowed 16 KiB.
    // Only StackChan opts into PSRAM for now; other boards keep their old placement.
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
    constexpr bool prefer_psram = true;
#else
    constexpr bool prefer_psram = false;
#endif
    constexpr unsigned opus_stack_bytes = 24 * 1024;
    const auto stack_location =
        task_memory::CreatePreferPsram<AudioService, &AudioService::OpusCodecTask>(
            "opus_codec", opus_stack_bytes, this, 5, &opus_codec_task_handle_, prefer_psram);
    if (stack_location == task_memory::StackLocation::Failed) {
        ESP_LOGE(TAG, "[STACK_DIAG] opus_codec task creation failed");
        Stop();
        return false;
    } else {
        ESP_LOGI(TAG, "[STACK_DIAG] opus_codec stack=%s bytes=%u",
                 stack_location == task_memory::StackLocation::Psram ? "PSRAM" : "INTERNAL",
                 opus_stack_bytes);
    }
    LogAudioMemory("after_opus_task");
    return true;
}

void AudioService::Stop() {
    esp_timer_stop(audio_power_timer_);
    service_stopped_.store(true);
    xEventGroupSetBits(event_group_, AS_EVENT_AUDIO_TESTING_RUNNING | AS_EVENT_WAKE_WORD_RUNNING |
                                         AS_EVENT_AUDIO_PROCESSOR_RUNNING);

    bool notify_drained = false;
    {
        std::lock_guard<std::mutex> lock(audio_queue_mutex_);
        ++playback_generation_;
        speech_output_samples_ = 0;
        timestamp_queue_.clear();
        audio_send_queue_.clear();
        audio_encode_queue_.clear();
        audio_decode_queue_.clear();
        audio_playback_queue_.clear();
        wake_reply_pcm_.reset();
        wake_reply_offset_ = 0;
        audio_testing_queue_.clear();
        notify_drained = MarkPlaybackDrainedLocked();
        codec_work_cv_.notify_all();
        output_work_cv_.notify_all();
        decode_space_cv_.notify_all();
    }
    if (notify_drained && callbacks_.on_playback_drained) {
        callbacks_.on_playback_drained();
    }
}

bool AudioService::ReadAudioData(std::vector<int16_t>& data, int sample_rate, int samples) {
    stackchan::contention::Scope contention_mic(stackchan::contention::Kind::Mic);
    if (!codec_->input_enabled()) {
        esp_timer_stop(audio_power_timer_);
        esp_timer_start_periodic(audio_power_timer_, AUDIO_POWER_CHECK_INTERVAL_MS * 1000);
        codec_->EnableInput(true);
    }

    if (codec_->input_sample_rate() != sample_rate) {
        data.resize(samples * codec_->input_sample_rate() / sample_rate * codec_->input_channels());
        if (!codec_->InputData(data)) {
            return false;
        }
        if (input_resampler_ != nullptr) {
            std::lock_guard<std::mutex> lock(input_resampler_mutex_);
            uint32_t in_sample_num = data.size() / codec_->input_channels();
            uint32_t output_samples = 0;
            esp_ae_rate_cvt_get_max_out_sample_num(input_resampler_, in_sample_num,
                                                   &output_samples);
            auto& resampled = input_resample_buffer_;
            resampled.clear(); // preserve the old value-initialized scratch semantics
            resampled.resize(output_samples * codec_->input_channels());
            uint32_t actual_output = output_samples;
            esp_ae_rate_cvt_process(input_resampler_, (esp_ae_sample_t)data.data(), in_sample_num,
                                    (esp_ae_sample_t)resampled.data(), &actual_output);
            resampled.resize(actual_output * codec_->input_channels());
            data.swap(resampled);
        }
    } else {
        data.resize(samples * codec_->input_channels());
        if (!codec_->InputData(data)) {
            return false;
        }
    }

    /* Update the last input time */
    last_input_us_.store(esp_timer_get_time(), std::memory_order_relaxed);
    debug_statistics_.input_count++;

#if CONFIG_USE_AUDIO_DEBUGGER
    // 音频调试：发送原始音频数据
    if (audio_debugger_ == nullptr) {
        audio_debugger_ = std::make_unique<AudioDebugger>();
    }
    audio_debugger_->Feed(data);
#endif

    contention_mic.Finish(data.size() * sizeof(int16_t));
    return true;
}

void AudioService::AudioInputTask() {
    constexpr EventBits_t kAudioInputActiveBits = AS_EVENT_AUDIO_TESTING_RUNNING |
                                                  AS_EVENT_WAKE_WORD_RUNNING |
                                                  AS_EVENT_AUDIO_PROCESSOR_RUNNING;

    // Diagnostic-only timing: collect in the input task, log at most once/10 s.
    // Each sample is one microphone read plus one audio-engine Feed call.
    uint64_t read_total_us = 0;
    uint64_t feed_total_us = 0;
    uint32_t read_max_us = 0;
    uint32_t feed_max_us = 0;
    uint32_t input_frames = 0;
    uint32_t read_failures = 0;
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
    AudioSignalStats mic1_stats;
    AudioSignalStats mic2_stats;
#endif
    // The active event-group bits remain set throughout capture, so a successful
    // read/feed loop can run continuously on core 0 at priority 8. Give IDLE0
    // a brief scheduling window periodically to prevent task WDT starvation
    // without adding a delay to every 10-ms audio frame. Yield every 100 ms
    // rather than 500 ms to give IDLE0 more frequent watchdog feed opportunities.
    uint32_t frames_since_idle_yield = 0;
    // Input engines read from this buffer without taking ownership. Reuse
    // capacity across 10-ms frames instead of allocating on every read.
    std::vector<int16_t> capture_data;
#if defined(CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X)
    std::vector<int16_t> physical_mics_16k;
#endif
    int64_t timing_last_log_us = esp_timer_get_time();
    auto report_input_timing = [&]() {
        const int64_t now = esp_timer_get_time();
        if (now - timing_last_log_us < 10000000) return;
        ESP_LOGI(TAG,
                 "[AUDIO_TIMING] input frames=%lu read_avg=%luus read_max=%luus "
                 "feed_avg=%luus feed_max=%luus read_fail=%lu /10s",
                 static_cast<unsigned long>(input_frames),
                 static_cast<unsigned long>(input_frames ? read_total_us / input_frames : 0),
                 static_cast<unsigned long>(read_max_us),
                 static_cast<unsigned long>(input_frames ? feed_total_us / input_frames : 0),
                 static_cast<unsigned long>(feed_max_us),
                 static_cast<unsigned long>(read_failures));
        // Stack high-water marks are measured in bytes by ESP-IDF. Read only
        // while the audio service is active; do not change task stack sizes.
#if (INCLUDE_uxTaskGetStackHighWaterMark == 1)
        ESP_LOGI(TAG, "[STACK_DIAG] audio_input_free=%u audio_output_free=%u opus_codec_free=%u",
                 (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                 audio_output_task_handle_ ? (unsigned)uxTaskGetStackHighWaterMark(audio_output_task_handle_) : 0u,
                 opus_codec_task_handle_ ? (unsigned)uxTaskGetStackHighWaterMark(opus_codec_task_handle_) : 0u);
#endif
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
        LogAudioSignal("mic1_16k", mic1_stats);
        LogAudioSignal("mic2_16k", mic2_stats);
#endif
        input_frames = read_failures = read_max_us = feed_max_us = 0;
        read_total_us = feed_total_us = 0;
        timing_last_log_us = now;
    };

    while (true) {
        EventBits_t bits = xEventGroupWaitBits(
            event_group_, kAudioInputActiveBits | AS_EVENT_AUDIO_INPUT_STOP_REQUEST, pdFALSE,
            pdFALSE, portMAX_DELAY);

        if (service_stopped_.load()) {
            // ADC continuous mode keeps its hardware mutex from start until stop,
            // so the input task that started it must also stop it before exiting.
            if (codec_->input_enabled()) {
                codec_->EnableInput(false);
            }
            break;
        }

        if (bits & AS_EVENT_AUDIO_INPUT_STOP_REQUEST) {
            xEventGroupClearBits(event_group_, AS_EVENT_AUDIO_INPUT_STOP_REQUEST);

            // Recheck the active state in this task. Audio capture may have been
            // enabled after the timer posted the stop request.
            bits = xEventGroupGetBits(event_group_);
            if ((bits & kAudioInputActiveBits) == 0) {
                if (codec_->input_enabled()) {
                    codec_->EnableInput(false);
                }
                // Do not process the stale active bits returned by waitBits().
                continue;
            }
        }

        if (audio_input_need_warmup_.exchange(false)) {
            vTaskDelay(pdMS_TO_TICKS(120));
            continue;
        }

        /* Used for audio testing in NetworkConfiguring mode by clicking the BOOT button */
        if (bits & AS_EVENT_AUDIO_TESTING_RUNNING) {
            bool testing_queue_full = false;
            {
                std::lock_guard<std::mutex> lock(audio_queue_mutex_);
                testing_queue_full = audio_testing_queue_.full();
            }
            if (testing_queue_full) {
                ESP_LOGW(TAG, "Audio testing queue is full, stopping audio testing");
                EnableAudioTesting(false);
                continue;
            }
            std::vector<int16_t> data;
            int samples = OPUS_FRAME_DURATION_MS * 16000 / 1000;
            if (ReadAudioData(data, 16000, samples)) {
                const size_t channels = codec_->input_channels();
                if (channels > 1) {
                    // 音声テスト用Opusはモノラルなので、MM/MMRでも先頭マイクだけを送る。
                    auto mono_data = std::vector<int16_t>(data.size() / channels);
                    for (size_t i = 0, j = 0; i < mono_data.size(); ++i, j += channels) {
                        mono_data[i] = data[j];
                    }
                    data = std::move(mono_data);
                }
                PushTaskToEncodeQueue(kAudioTaskTypeEncodeToTestingQueue, std::move(data));
                continue;
            }
        }

        /* Feed the selected audio engine */
        if (bits & (AS_EVENT_WAKE_WORD_RUNNING | AS_EVENT_AUDIO_PROCESSOR_RUNNING)) {
            int samples = 160;  // 10ms
            const int64_t read_begin = esp_timer_get_time();
            const bool read_ok = ReadAudioData(capture_data, 16000, samples);
            const int64_t read_end = esp_timer_get_time();
            if (read_ok) {
#if defined(CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X)
                const auto* mics = codec_->PhysicalMicrophones();
                if (mics && !mics->empty() && codec_->input_sample_rate() != 16000) {
                    uint32_t capacity = 0;
                    const auto frames = static_cast<uint32_t>(mics->size() / 2);
                    if (physical_mic_resampler_ &&
                        esp_ae_rate_cvt_get_max_out_sample_num(physical_mic_resampler_, frames, &capacity) ==
                            ESP_AE_ERR_OK && capacity > 0) {
                        physical_mics_16k.resize(capacity * 2);
                        if (esp_ae_rate_cvt_process(physical_mic_resampler_,
                                const_cast<int16_t*>(mics->data()), frames, physical_mics_16k.data(),
                                &capacity) == ESP_AE_ERR_OK) {
                            physical_mics_16k.resize(capacity * 2);
                            mics = &physical_mics_16k;
                        } else {
                            esp_ae_rate_cvt_reset(physical_mic_resampler_);
                            mics = nullptr;
                        }
                    } else {
                        mics = nullptr;
                    }
                }
                if (mics && mics->size() >= 2) {
                    Board::GetInstance().OnAudioInputFrame(mics->data(), mics->size() / 2, 2, 2);
                    if (bits & AS_EVENT_AUDIO_PROCESSOR_RUNNING) {
                        mic1_stats.Observe(mics->data(), mics->size(), 2);
                        mic2_stats.Observe(mics->data() + 1, mics->size() - 1, 2);
                    }
                }
#elif CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN
                const size_t channels = codec_->input_channels();
                const size_t microphone_channels = channels - (codec_->input_reference() ? 1u : 0u);
                // The StackChan board copies MIC1/MIC2 into a bounded PSRAM
                // ring. This hook must never block or perform network I/O.
                Board::GetInstance().OnAudioInputFrame(capture_data.data(),
                                                       capture_data.size() / channels, channels,
                                                       microphone_channels);
                if (bits & AS_EVENT_AUDIO_PROCESSOR_RUNNING) {
                    mic1_stats.Observe(capture_data.data(), capture_data.size(), channels);
                    if (microphone_channels >= 2 && capture_data.size() > 1) {
                        // 2本目が実際に別信号を出しているかCOMログで確認できるようにする。
                        mic2_stats.Observe(capture_data.data() + 1, capture_data.size() - 1,
                                           channels);
                    }
                }
#endif
                const int64_t feed_begin = esp_timer_get_time();
                audio_engine_->Feed(std::move(capture_data));
                const int64_t feed_end = esp_timer_get_time();
                const auto read_us = static_cast<uint32_t>(read_end - read_begin);
                const auto feed_us = static_cast<uint32_t>(feed_end - feed_begin);
                read_total_us += read_us;
                feed_total_us += feed_us;
                read_max_us = std::max(read_max_us, read_us);
                feed_max_us = std::max(feed_max_us, feed_us);
                ++input_frames;
                report_input_timing();
                if (++frames_since_idle_yield >= 10) {
                    frames_since_idle_yield = 0;
                    // A FreeRTOS delay (not taskYIELD) lets lower-priority
                    // idle tasks run, including the core-0 watchdog feeder.
                    vTaskDelay(1);
                }
                continue;
            }
#if defined(CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X)
            if (physical_mic_resampler_) esp_ae_rate_cvt_reset(physical_mic_resampler_);
#endif
            ++read_failures;
            report_input_timing();
        }

        // Read timeout/error should not terminate the input task.
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    ESP_LOGW(TAG, "Audio input task stopped");
}

void AudioService::AudioOutputTask() {
    while (true) {
        std::unique_lock<std::mutex> lock(audio_queue_mutex_);
        output_work_cv_.wait(
            lock, [this]() { return wake_reply_pcm_ || !audio_playback_queue_.empty() || service_stopped_.load(); });
        if (service_stopped_.load()) {
            break;
        }

        AudioTask task;
        const bool local_wake_reply = static_cast<bool>(wake_reply_pcm_);
        if (local_wake_reply) {
            task.type = kAudioTaskTypeDecodeToPlaybackQueue;
            const size_t count = std::min<size_t>(wake_reply::Rate * OPUS_FRAME_DURATION_MS / 1000,
                wake_reply_pcm_->count - wake_reply_offset_);
            const auto* first = wake_reply_pcm_->data + wake_reply_offset_;
            task.pcm = playback_pcm_recycler_.Take();
            task.pcm.assign(first, first + count);
            wake_reply_offset_ += count;
            if (wake_reply_offset_ == wake_reply_pcm_->count) {
                wake_reply_pcm_.reset();
                wake_reply_offset_ = 0;
            }
        } else {
            task = std::move(audio_playback_queue_.front());
            audio_playback_queue_.pop_front();
            codec_work_cv_.notify_one(); // A playback slot is now available.
        }
        output_in_flight_ = true;
        const uint32_t generation = playback_generation_.load();
        const uint32_t diag_epoch = playback_diag_epoch_;
        const uint64_t before_write_samples = speech_output_samples_;
        lock.unlock();

        if (!codec_->output_enabled()) {
            esp_timer_stop(audio_power_timer_);
            esp_timer_start_periodic(audio_power_timer_, AUDIO_POWER_CHECK_INTERVAL_MS * 1000);
            codec_->EnableOutput(true);
        }

        if (task.playback_id != 0 && callbacks_.on_playback_progress) {
            callbacks_.on_playback_progress(task.playback_id, task.media_position_ms);
        }

        bool pcm_subtitle_clock = false;
        const auto output_rate = codec_->output_sample_rate();
        if (task.playback_id == 0 && !task.pcm.empty() && output_rate > 0 &&
            generation == playback_generation_.load() && callbacks_.on_speech_before_write) {
            pcm_subtitle_clock = callbacks_.on_speech_before_write(
                generation, static_cast<uint32_t>(before_write_samples * 1000 / output_rate));
        }
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
        // Publish the mouth level before the blocking codec write, like the
        // subtitle clock above; after the write it lags audible PCM by a
        // frame plus the update/LVGL cadence.
        if (stackchan_speech_pcm_average && !task.pcm.empty() &&
            task.playback_id == 0 &&
            generation == playback_generation_.load()) {
            uint64_t energy = 0;
            for (int16_t value : task.pcm)
                energy += static_cast<uint32_t>(value < 0 ? -value : value);
            stackchan_speech_pcm_average(
                static_cast<uint32_t>(energy / task.pcm.size()));
        }
#endif
        const int64_t output_started = esp_timer_get_time();
        codec_->OutputData(task.pcm);
        const int64_t output_finished = esp_timer_get_time();
        stackchan::contention::Record(stackchan::contention::Kind::Output, output_started,
            output_finished, task.pcm.size() * sizeof(int16_t));

        // Use the PCM submitted to the speaker as the only subtitle clock.
        // Notifications have a separate non-zero playback_id.
        lock.lock();
        uint64_t total_samples = 0;
        if (generation == playback_generation_.load() && task.playback_id == 0) {
            total_samples = (speech_output_samples_ += task.pcm.size());
            if (local_wake_reply) wake_reply_output_samples_ += task.pcm.size();
        }
        lock.unlock();
        if (total_samples != 0) {
            if (speech_pause_seen_generation_ != generation) {
                speech_pause_seen_generation_ = generation;
                speech_last_progress_ms_ = 0;
                speech_silence_samples_ = 0;
                speech_last_pause_samples_ = 0;
                speech_has_voice_ = false;
            }
            const auto sample_rate = codec_->output_sample_rate();
            if (sample_rate > 0) {
                const uint32_t played_ms =
                    static_cast<uint32_t>(total_samples * 1000 / sample_rate);
                if (!pcm_subtitle_clock && callbacks_.on_speech_playback_progress &&
                    (speech_last_progress_ms_ == 0 || played_ms - speech_last_progress_ms_ >= 180)) {
                    speech_last_progress_ms_ = played_ms;
                    callbacks_.on_speech_playback_progress(generation, played_ms);
                }

                // Detect a return to speech after >= 120 ms of low-energy PCM.
                // This is a phrase-boundary *candidate*, not a guaranteed
                // punctuation/word alignment. A single 10-ms window avoids
                // treating a brief zero crossing as a pause.
                const size_t window = static_cast<size_t>(sample_rate / 100);
                if (window != 0) {
                    uint64_t total_energy = 0;
                    const uint64_t start_sample = total_samples - task.pcm.size();
                    for (size_t pos = 0; pos < task.pcm.size();) {
                        const size_t end = std::min(pos + window, task.pcm.size());
                        uint64_t energy = 0;
                        for (size_t i = pos; i < end; ++i) {
                            const int32_t value = task.pcm[i];
                            energy += static_cast<uint32_t>(value < 0 ? -value : value);
                        }
                        total_energy += energy;
                        const bool quiet = energy < 300u * (end - pos);
                        if (quiet) {
                            if (speech_has_voice_) speech_silence_samples_ += end - pos;
                        } else {
                            const uint64_t at_sample = start_sample + pos;
                            if (speech_has_voice_ &&
                                speech_silence_samples_ >=
                                    static_cast<uint64_t>(sample_rate) * 120 / 1000 &&
                                at_sample >= speech_last_pause_samples_ +
                                    static_cast<uint64_t>(sample_rate) * 700 / 1000 &&
                                !pcm_subtitle_clock && callbacks_.on_speech_phrase_boundary) {
                                speech_last_pause_samples_ = at_sample;
                                callbacks_.on_speech_phrase_boundary(
                                    generation, static_cast<uint32_t>(at_sample * 1000 / sample_rate));
                            }
                            speech_has_voice_ = true;
                            speech_silence_samples_ = 0;
                        }
                        pos = end;
                    }
                }
            }
        }

        /* Update the last output time */
        last_output_us_.store(esp_timer_get_time(), std::memory_order_relaxed);
        debug_statistics_.playback_count++;

        bool notify_drained = false;
        lock.lock();
#if CONFIG_USE_SERVER_AEC
        /* Record the timestamp for server AEC */
        if (generation == playback_generation_.load() && task.timestamp > 0) {
            if (timestamp_queue_.full()) {
                timestamp_queue_.pop_front();
            }
            timestamp_queue_.push_back(task.timestamp);
        }
#endif
        if (generation == playback_generation_.load() &&
            diag_epoch == playback_diag_epoch_ && task.playback_id == 0) {
            ++playback_diag_.output;
            const auto duration = static_cast<uint32_t>(output_finished - output_started);
            if (duration > playback_diag_.output_max_us) playback_diag_.output_max_us = duration;
            if (playback_diag_.last_output_us) {
                const auto gap = static_cast<uint32_t>((output_finished - playback_diag_.last_output_us) / 1000);
                if (gap > playback_diag_.output_gap_max_ms) playback_diag_.output_gap_max_ms = gap;
            }
            playback_diag_.last_output_us = output_finished;
        }
        output_in_flight_ = false;
        notify_drained = MarkPlaybackDrainedLocked();
        lock.unlock();
        RecyclePcm(playback_pcm_recycler_, std::move(task.pcm));

        if (notify_drained && callbacks_.on_playback_drained) {
            callbacks_.on_playback_drained();
        }
    }

    ESP_LOGW(TAG, "Audio output task stopped");
}

void AudioService::OpusCodecTask() {
    // Resampler scratch belongs to the codec task; swap rather than allocate
    // and discard an intermediate PCM vector every frame.
    std::vector<int16_t> resample_scratch;
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
    AudioSignalStats encode_stats;
    int64_t encode_stats_at = esp_timer_get_time();
#endif
    while (true) {
        std::unique_lock<std::mutex> lock(audio_queue_mutex_);
        codec_work_cv_.wait(lock, [this]() {
            return service_stopped_.load() || !audio_encode_queue_.empty() ||
                   (!audio_decode_queue_.empty() &&
                    audio_playback_queue_.size() < MAX_PLAYBACK_TASKS_IN_QUEUE);
        });
        if (service_stopped_.load()) {
            break;
        }

        /* Decode the audio from decode queue */
        if (!audio_decode_queue_.empty() &&
            audio_playback_queue_.size() < MAX_PLAYBACK_TASKS_IN_QUEUE) {
            auto packet = std::move(audio_decode_queue_.front());
            audio_decode_queue_.pop_front();
            decode_in_flight_ = true;
            const uint32_t generation = playback_generation_;
            const uint32_t diag_epoch = playback_diag_epoch_;
            decode_space_cv_.notify_one();
            lock.unlock();

            AudioTask task;
            task.type = kAudioTaskTypeDecodeToPlaybackQueue;
            task.timestamp = packet->timestamp;
            task.playback_id = packet->playback_id;
            task.media_position_ms = packet->media_position_ms;
            task.pcm = playback_pcm_recycler_.Take();

            const int64_t decode_started = esp_timer_get_time();
            bool decoded = false;
            if (SetDecodeSampleRate(packet->sample_rate, packet->frame_duration)) {
                task.pcm.resize(decoder_frame_size_);
                size_t samples = 0;
                int ret = 0;
                std::unique_lock<std::mutex> decoder_lock(decoder_mutex_);
                const bool frame_ok = DecodeOpusFrame(opus_decoder_, packet->payload.data(),
                    packet->payload.size(), task.pcm.data(), task.pcm.size(), samples, ret);
                decoder_lock.unlock();
                if (frame_ok) {
                    task.pcm.resize(samples);
                    if (decoder_sample_rate_ != codec_->output_sample_rate() &&
                        output_resampler_ != nullptr) {
                        uint32_t target_size = 0;
                        esp_ae_rate_cvt_get_max_out_sample_num(output_resampler_, task.pcm.size(),
                                                               &target_size);
                        auto& resampled = resample_scratch;
                        resampled.clear();
                        resampled.resize(target_size);
                        uint32_t actual_output = target_size;
                        esp_ae_rate_cvt_process(output_resampler_, (esp_ae_sample_t)task.pcm.data(),
                                                task.pcm.size(), (esp_ae_sample_t)resampled.data(),
                                                &actual_output);
                        resampled.resize(actual_output);
                        task.pcm.swap(resampled);
                    }
                    decoded = true;
                } else {
                    ESP_LOGE(TAG, "Failed to decode audio after resize, error code: %d", ret);
                }
            } else {
                ESP_LOGE(TAG, "Audio decoder is not configured");
            }

            const auto decode_finished = esp_timer_get_time();
            const auto decode_us = static_cast<uint32_t>(decode_finished - decode_started);
            stackchan::contention::Record(stackchan::contention::Kind::Decode, decode_started,
                decode_finished, packet->payload.size(), decoded ? 0 : 1);
            lock.lock();
            if (diag_epoch == playback_diag_epoch_ && packet->playback_id == 0) {
                if (decode_us > playback_diag_.decode_max_us) playback_diag_.decode_max_us = decode_us;
                if (!decoded) ++playback_diag_.decode_failed;
                else if (generation != playback_generation_ || service_stopped_.load()) ++playback_diag_.decode_stale;
                else ++playback_diag_.decoded;
            }
            if (decoded && generation == playback_generation_ && !service_stopped_.load()) {
                audio_playback_queue_.push_back(std::move(task));
                output_work_cv_.notify_one();
            }
            decode_in_flight_ = false;
            debug_statistics_.decode_count++;
            const bool notify_drained = MarkPlaybackDrainedLocked();
            lock.unlock();
            RecyclePcm(playback_pcm_recycler_, std::move(task.pcm));
            if (notify_drained && callbacks_.on_playback_drained) {
                callbacks_.on_playback_drained();
            }
            lock.lock();
        }
        /* Encode the audio to send queue */
        if (!audio_encode_queue_.empty()) {
            auto task = std::move(audio_encode_queue_.front());
            audio_encode_queue_.pop_front();
            lock.unlock();

            auto packet = task.type == kAudioTaskTypeEncodeToSendQueue ? send_packet_recycler_.Take() : nullptr;
            if (!packet) packet = std::make_unique<AudioStreamPacket>();
            packet->playback_id = 0;
            packet->media_position_ms = 0;
            packet->frame_duration = OPUS_FRAME_DURATION_MS;
            packet->sample_rate = 16000;
            packet->timestamp = task.timestamp;

            if (opus_encoder_ != nullptr && task.pcm.size() == encoder_frame_size_) {
#if CONFIG_BOARD_TYPE_STACKCHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN || CONFIG_BOARD_TYPE_M5STACK_STACK_CHAN_P4X
                if (task.type == kAudioTaskTypeEncodeToSendQueue) {
                    encode_stats.Observe(task.pcm.data(), task.pcm.size());
                    const int64_t now = esp_timer_get_time();
                    if (now - encode_stats_at >= 10000000) {
                        LogAudioSignal("pre_opus", encode_stats);
                        encode_stats_at = now;
                    }
                }
#endif
                packet->payload.resize(encoder_outbuf_size_);
                esp_audio_enc_in_frame_t in = {
                    .buffer = (uint8_t*)(task.pcm.data()),
                    .len = (uint32_t)(encoder_frame_size_ * sizeof(int16_t)),
                };
                esp_audio_enc_out_frame_t out = {
                    .buffer = packet->payload.data(),
                    .len = (uint32_t)encoder_outbuf_size_,
                    .encoded_bytes = 0,
                };
                stackchan::contention::Scope contention_encode(stackchan::contention::Kind::Encode);
                auto ret = esp_opus_enc_process(opus_encoder_, &in, &out);
                contention_encode.Finish(ret == ESP_AUDIO_ERR_OK ? out.encoded_bytes : 0,
                                         ret == ESP_AUDIO_ERR_OK ? 0 : 1);
                if (ret == ESP_AUDIO_ERR_OK) {
                    packet->payload.resize(out.encoded_bytes);

                    if (task.type == kAudioTaskTypeEncodeToSendQueue) {
                        std::unique_ptr<AudioStreamPacket> dropped_packet;
                        {
                            std::lock_guard<std::mutex> lock2(audio_queue_mutex_);
                            /* Never let a full send queue stall encoding: stale realtime
                             * audio is useless to the server, so drop the oldest packet. */
                            if (audio_send_queue_.size() >= MAX_SEND_PACKETS_IN_QUEUE) {
                                dropped_packet = std::move(audio_send_queue_.front());
                                audio_send_queue_.pop_front();
                            }
                            audio_send_queue_.push_back(std::move(packet));
                        }
                        RecycleSendPacket(std::move(dropped_packet));
                        if (callbacks_.on_send_queue_available) {
                            callbacks_.on_send_queue_available();
                        }
                    } else if (task.type == kAudioTaskTypeEncodeToTestingQueue) {
                        bool testing_queue_full = false;
                        {
                            std::lock_guard<std::mutex> lock2(audio_queue_mutex_);
                            testing_queue_full = !audio_testing_queue_.push_back(std::move(packet));
                        }
                        if (testing_queue_full && callbacks_.on_audio_testing_queue_full) {
                            callbacks_.on_audio_testing_queue_full();
                        }
                    }
                    debug_statistics_.encode_count++;
                } else {
                    ESP_LOGE(TAG, "Failed to encode audio, error code: %d", ret);
                }
            } else {
                ESP_LOGE(TAG,
                         "Failed to encode audio: encoder not configured or invalid frame size "
                         "(got %u, expected %u)",
                         task.pcm.size(), encoder_frame_size_);
            }
            if (task.type == kAudioTaskTypeEncodeToSendQueue) {
                RecyclePcm(encode_pcm_recycler_, std::move(task.pcm));
                RecycleSendPacket(std::move(packet));
            }
            lock.lock();
        }
    }

    ESP_LOGW(TAG, "Opus codec task stopped");
}

bool AudioService::SetDecodeSampleRate(int sample_rate, int frame_duration) {
    if (!IsOpusDecodeFormatSupported(sample_rate, frame_duration)) {
        ESP_LOGW(TAG, "Unsupported audio format %d Hz / %d ms", sample_rate, frame_duration);
        return false;
    }
    if (opus_decoder_ != nullptr && decoder_sample_rate_ == sample_rate &&
        decoder_duration_ms_ == frame_duration &&
        (sample_rate == codec_->output_sample_rate() || output_resampler_ != nullptr)) {
        return true;
    }
    std::lock_guard<std::mutex> decoder_lock(decoder_mutex_);
    if (opus_decoder_ != nullptr) {
        esp_opus_dec_close(opus_decoder_);
        opus_decoder_ = nullptr;
    }
    if (output_resampler_ != nullptr) {
        esp_ae_rate_cvt_close(output_resampler_);
        output_resampler_ = nullptr;
    }
    // Release the old buffers before allocating new ones on RAM-constrained boards.
    const auto ret = OpenOpusFrameDecoder(sample_rate, frame_duration, &opus_decoder_);
    if (opus_decoder_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create audio decoder, error code: %d", ret);
        return false;
    }
    if (sample_rate != codec_->output_sample_rate()) {
        ESP_LOGI(TAG, "Resampling audio from %d to %d", sample_rate, codec_->output_sample_rate());
        esp_ae_rate_cvt_cfg_t output_resampler_cfg =
            RATE_CVT_CFG(sample_rate, codec_->output_sample_rate(), ESP_AUDIO_MONO);
        const auto resampler_ret = esp_ae_rate_cvt_open(&output_resampler_cfg, &output_resampler_);
        if (output_resampler_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create output resampler, error code: %d", resampler_ret);
            return false;
        }
    }
    decoder_sample_rate_ = sample_rate;
    decoder_duration_ms_ = frame_duration;
    decoder_frame_size_ = sample_rate / 1000 * frame_duration;
    return true;
}

void AudioService::PushTaskToEncodeQueue(AudioTaskType type, std::vector<int16_t>&& pcm) {
    AudioTask task;
    task.type = type;
    task.pcm = std::move(pcm);

    uint32_t dropped_total = 0;
    std::vector<int16_t> dropped_pcm;
    {
        /* Push the task to the encode queue */
        std::unique_lock<std::mutex> lock(audio_queue_mutex_);

        /* If the task is to send queue, we need to set the timestamp */
        if (type == kAudioTaskTypeEncodeToSendQueue && !timestamp_queue_.empty()) {
            task.timestamp = timestamp_queue_.front();
            timestamp_queue_.pop_front();
        }

        /* Microphone audio is realtime, so drop the oldest frame instead of blocking.
         * Blocking here would stall the audio engine task (AFE fetch) and deadlock the
         * whole input pipeline when the send queue stops being drained (e.g. network
         * congestion or a failed UDP send). */
        if (audio_encode_queue_.size() >= MAX_ENCODE_TASKS_IN_QUEUE) {
            if (audio_encode_queue_.front().type == kAudioTaskTypeEncodeToSendQueue)
                dropped_pcm = std::move(audio_encode_queue_.front().pcm);
            audio_encode_queue_.pop_front();
            dropped_total = ++debug_statistics_.encode_drop_count;
        }
        audio_encode_queue_.push_back(std::move(task));
        codec_work_cv_.notify_one();
    }
    RecyclePcm(encode_pcm_recycler_, std::move(dropped_pcm));

    /* Log outside the lock (UART writes are slow and would starve the codec task),
     * at most once per second. */
    if (dropped_total > 0) {
        int64_t now = esp_timer_get_time();
        if (now - last_encode_drop_log_time_ >= 1000000) {
            last_encode_drop_log_time_ = now;
            ESP_LOGW(TAG, "Encode queue is full, dropping oldest frame (dropped %lu so far)",
                     (unsigned long)dropped_total);
        }
    }
}

bool AudioService::PushPacketToDecodeQueue(std::unique_ptr<AudioStreamPacket> packet, bool wait) {
    std::unique_lock<std::mutex> lock(audio_queue_mutex_);
    const uint32_t generation = playback_generation_;
    if (audio_decode_queue_.size() >= MAX_DECODE_PACKETS_IN_QUEUE) {
        if (wait) {
            decode_space_cv_.wait(lock, [this, generation]() {
                return service_stopped_.load() || generation != playback_generation_ ||
                       audio_decode_queue_.size() < MAX_DECODE_PACKETS_IN_QUEUE;
            });
        } else {
            return false;
        }
    }
    if (service_stopped_.load() || generation != playback_generation_) {
        return false;
    }
    playback_drained_notified_ = false;
    audio_decode_queue_.push_back(std::move(packet));
    codec_work_cv_.notify_one();
    return true;
}

void AudioService::RecyclePcm(AudioBufferRecycler<std::vector<int16_t>, 3>& recycler,
                              std::vector<int16_t> pcm) {
    // Do not retain unusually large format buffers in the normal PCM pool.
    if (pcm.capacity() != 0 && pcm.capacity() <= 4096) {
        pcm.clear();
        recycler.Put(std::move(pcm));
    }
}

void AudioService::RecycleSendPacket(std::unique_ptr<AudioStreamPacket> packet) {
    if (packet && packet->payload.capacity() <= 4096) {
        packet->payload.clear();
        send_packet_recycler_.Put(std::move(packet));
    }
}

bool AudioService::HasPendingSendPackets() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    return !audio_send_queue_.empty();
}

void AudioService::DiscardSendQueue() {
    // One bounded clear under the ownership lock instead of a repeated pop
    // that races indefinitely with an active producer. No task waits for
    // send-queue space: realtime input already drops its oldest frame.
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    audio_send_queue_.clear();
}

std::unique_ptr<AudioStreamPacket> AudioService::PopPacketFromSendQueue() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    if (audio_send_queue_.empty()) {
        return nullptr;
    }
    auto packet = std::move(audio_send_queue_.front());
    audio_send_queue_.pop_front();
    return packet;
}

void AudioService::EncodeWakeWord() {
    if (audio_engine_) {
        audio_engine_->EncodeWakeWordData();
    }
}

const std::string& AudioService::GetLastWakeWord() const {
    static const std::string empty;
    return audio_engine_ ? audio_engine_->GetLastDetectedWakeWord() : empty;
}

std::vector<std::string> AudioService::GetWakeWords() const {
    return audio_engine_initialized_ ? audio_engine_->GetWakeWords() : std::vector<std::string>{};
}

std::unique_ptr<AudioStreamPacket> AudioService::PopWakeWordPacket() {
    auto packet = std::make_unique<AudioStreamPacket>();
    if (audio_engine_ && audio_engine_->GetWakeWordOpus(packet->payload)) {
        return packet;
    }
    return nullptr;
}

void AudioService::EnableWakeWordDetection(bool enable) {
    ESP_LOGD(TAG, "%s wake word detection", enable ? "Enabling" : "Disabling");
    if (enable) {
        if (!InitializeAudioEngine()) {
            xEventGroupClearBits(event_group_, AS_EVENT_WAKE_WORD_RUNNING);
            return;
        }
#if !(CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31)
        auto* lite_engine = static_cast<LiteAudioEngine*>(audio_engine_.get());
        if (!lite_engine->RestoreWakeWordResources()) {
            xEventGroupClearBits(event_group_, AS_EVENT_WAKE_WORD_RUNNING);
            return;
        }
#endif
        if (!audio_engine_->HasWakeWord()) {
            xEventGroupClearBits(event_group_, AS_EVENT_WAKE_WORD_RUNNING);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(input_resampler_mutex_);
            if (input_resampler_ != nullptr) {
                esp_ae_rate_cvt_reset(input_resampler_);
            }
        }
        audio_engine_->EnableWakeWordDetection(true);
        xEventGroupSetBits(event_group_, AS_EVENT_WAKE_WORD_RUNNING);
    } else {
        if (audio_engine_initialized_) {
            audio_engine_->EnableWakeWordDetection(false);
        }
        xEventGroupClearBits(event_group_, AS_EVENT_WAKE_WORD_RUNNING);
    }
}

void AudioService::ReleaseWakeWordResources() {
#if !(CONFIG_IDF_TARGET_ESP32S3 || CONFIG_IDF_TARGET_ESP32P4 || CONFIG_IDF_TARGET_ESP32S31)
    if (!audio_engine_initialized_) {
        return;
    }
    if (xEventGroupGetBits(event_group_) &
        (AS_EVENT_WAKE_WORD_RUNNING | AS_EVENT_AUDIO_PROCESSOR_RUNNING)) {
        ESP_LOGW(TAG, "Cannot release WakeNet while the audio engine is active");
        return;
    }
    static_cast<LiteAudioEngine*>(audio_engine_.get())->ReleaseWakeWordResources();
#endif
}

void AudioService::EnableVoiceProcessing(bool enable) {
    ESP_LOGD(TAG, "%s voice processing", enable ? "Enabling" : "Disabling");

    if (enable) {
        if (!InitializeAudioEngine()) {
            return;
        }
        ResetDecoder();
        audio_input_need_warmup_ = true;
        {
            std::lock_guard<std::mutex> lock(input_resampler_mutex_);
            if (input_resampler_ != nullptr) {
                esp_ae_rate_cvt_reset(input_resampler_);
            }
        }
        audio_engine_->EnableVoiceProcessing(true);
        xEventGroupSetBits(event_group_, AS_EVENT_AUDIO_PROCESSOR_RUNNING);
    } else {
        if (audio_engine_initialized_) {
            audio_engine_->EnableVoiceProcessing(false);
        }
        xEventGroupClearBits(event_group_, AS_EVENT_AUDIO_PROCESSOR_RUNNING);
    }
}

void AudioService::EnableAudioTesting(bool enable) {
    ESP_LOGI(TAG, "%s audio testing", enable ? "Enabling" : "Disabling");
    if (enable) {
        xEventGroupSetBits(event_group_, AS_EVENT_AUDIO_TESTING_RUNNING);
    } else {
        xEventGroupClearBits(event_group_, AS_EVENT_AUDIO_TESTING_RUNNING);
        /* Copy audio_testing_queue_ to audio_decode_queue_ */
        std::lock_guard<std::mutex> lock(audio_queue_mutex_);
        audio_decode_queue_.clear();
        audio_decode_queue_.swap(audio_testing_queue_);
        if (!audio_decode_queue_.empty()) {
            playback_drained_notified_ = false;
        }
        codec_work_cv_.notify_one();
        decode_space_cv_.notify_all();
    }
}

void AudioService::EnableDeviceAec(bool enable) {
    ESP_LOGI(TAG, "%s device AEC", enable ? "Enabling" : "Disabling");
    device_aec_enabled_ = enable;

    if (audio_engine_initialized_) {
        audio_engine_->EnableDeviceAec(enable);
    } else {
        ESP_LOGI(TAG, "Deferring AEC change until the audio engine is initialized");
    }
}

void AudioService::SetCallbacks(AudioServiceCallbacks& callbacks) { callbacks_ = callbacks; }

void AudioService::PlaySound(const std::string_view& ogg) {
    if (service_stopped_.load()) return;
    if (!codec_->output_enabled()) {
        esp_timer_stop(audio_power_timer_);
        esp_timer_start_periodic(audio_power_timer_, AUDIO_POWER_CHECK_INTERVAL_MS * 1000);
        codec_->EnableOutput(true);
    }

    const auto* buf = reinterpret_cast<const uint8_t*>(ogg.data());
    size_t size = ogg.size();

    auto demuxer = std::make_unique<OggDemuxer>();
    demuxer->OnPacket(
        [this](const uint8_t* data, int sample_rate, int frame_duration_ms, size_t size) {
            auto packet = std::make_unique<AudioStreamPacket>();
            packet->sample_rate = sample_rate;
            packet->frame_duration = frame_duration_ms;
            packet->payload.resize(size);
            std::memcpy(packet->payload.data(), data, size);
            PushPacketToDecodeQueue(std::move(packet), true);
        });
    demuxer->Reset();
    demuxer->Process(buf, size);
}

bool AudioService::IsIdle() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    return audio_encode_queue_.empty() && IsPlaybackDrainedLocked() && audio_testing_queue_.empty();
}

bool AudioService::IsPlaybackIdle() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    return IsPlaybackDrainedLocked();
}

void AudioService::BeginPlaybackDiagnostics() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    ++playback_diag_epoch_;
    playback_diag_ = {};
}

PlaybackDiagnostics AudioService::GetPlaybackDiagnostics() {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    auto snapshot = playback_diag_;
    snapshot.decode_queued = audio_decode_queue_.size();
    snapshot.pcm_queued = audio_playback_queue_.size();
    snapshot.decoding = decode_in_flight_;
    snapshot.outputting = output_in_flight_;
    return snapshot;
}

void AudioService::ResetDecoder() {
    bool notify_drained = false;
    {
        std::lock_guard<std::mutex> lock(audio_queue_mutex_);
        ++playback_generation_;
        speech_output_samples_ = 0;
        std::unique_lock<std::mutex> decoder_lock(decoder_mutex_);
        if (opus_decoder_ != nullptr) {
            esp_opus_dec_reset(opus_decoder_);
        }
        decoder_lock.unlock();
        timestamp_queue_.clear();
        audio_decode_queue_.clear();
        audio_playback_queue_.clear();
        wake_reply_pcm_.reset();
        wake_reply_offset_ = 0;
        audio_testing_queue_.clear();
        notify_drained = MarkPlaybackDrainedLocked();
        // Reset invalidates generation-bound producers even if no slot was popped.
        codec_work_cv_.notify_one();
        output_work_cv_.notify_one();
        decode_space_cv_.notify_all();
    }
    if (notify_drained && callbacks_.on_playback_drained) {
        callbacks_.on_playback_drained();
    }
}

bool AudioService::PlayWakeReply(std::shared_ptr<const wake_reply::Pcm> pcm,
                                 wake_reply::PlaybackReceipt* receipt) {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    if (receipt) *receipt = {};
    if (!pcm || !pcm->data || !pcm->count || pcm->count > wake_reply::MaxSamples ||
        !codec_ || codec_->output_sample_rate() != wake_reply::Rate ||
        service_stopped_.load() || !IsPlaybackDrainedLocked()) return false;
    const auto generation = ++playback_generation_;
    if (receipt) *receipt = {generation, pcm->count};
    speech_output_samples_ = 0;
    wake_reply_output_samples_ = 0;
    wake_reply_pcm_ = std::move(pcm);
    wake_reply_offset_ = 0;
    playback_drained_notified_ = false;
    output_work_cv_.notify_one();
    return true;
}

bool AudioService::WakeReplyPlaybackCompleted(const wake_reply::PlaybackReceipt& receipt) {
    std::lock_guard<std::mutex> lock(audio_queue_mutex_);
    return receipt.Completed(playback_generation_.load(), wake_reply_output_samples_,
                             IsPlaybackDrainedLocked());
}

bool AudioService::IsPlaybackDrainedLocked() const {
    return !wake_reply_pcm_ && audio_decode_queue_.empty() && audio_playback_queue_.empty() && !decode_in_flight_ &&
           !output_in_flight_;
}

bool AudioService::MarkPlaybackDrainedLocked() {
    if (!IsPlaybackDrainedLocked() || playback_drained_notified_) {
        return false;
    }
    playback_drained_notified_ = true;
    return true;
}

void AudioService::CheckAndUpdateAudioPowerState() {
    const int64_t now = esp_timer_get_time();
    const auto input_elapsed = (now - last_input_us_.load(std::memory_order_relaxed)) / 1000;
    const auto output_elapsed = (now - last_output_us_.load(std::memory_order_relaxed)) / 1000;
    if (input_elapsed > AUDIO_POWER_TIMEOUT_MS && codec_->input_enabled()) {
        // ADC continuous start/stop must run in the same task. Wake the audio
        // input task instead of closing the codec from the esp_timer task.
        xEventGroupSetBits(event_group_, AS_EVENT_AUDIO_INPUT_STOP_REQUEST);
    }
    if (output_elapsed > AUDIO_POWER_TIMEOUT_MS && codec_->output_enabled()) {
        // Keep TX clock when duplex RX is active; otherwise RX may stall on some boards.
        if (!(codec_->duplex() && codec_->input_enabled())) {
            codec_->EnableOutput(false);
        }
    }
    if (!codec_->input_enabled() && !codec_->output_enabled()) {
        esp_timer_stop(audio_power_timer_);
    }
}

void AudioService::SetModelsList(srmodel_list_t* models_list) {
    if (audio_engine_initialized_ && models_list_ != models_list) {
        ESP_LOGW(TAG, "Ignoring speech model replacement after audio engine initialization");
        return;
    }
    models_list_ = models_list;
}

bool AudioService::IsAfeWakeWord() {
    return audio_engine_initialized_ && audio_engine_->IsAfeWakeWord();
}

bool AudioService::InitializeAudioEngine() {
    if (!audio_engine_) {
        return false;
    }
    if (audio_engine_initialized_) {
        return true;
    }
    if (!audio_engine_->Initialize(codec_, OPUS_FRAME_DURATION_MS, models_list_)) {
        ESP_LOGE(TAG, "Failed to initialize audio engine");
        return false;
    }
    audio_engine_initialized_ = true;
    audio_engine_->EnableDeviceAec(device_aec_enabled_);
    return true;
}

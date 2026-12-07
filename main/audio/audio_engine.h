#ifndef AUDIO_ENGINE_H
#define AUDIO_ENGINE_H

#include <cstddef>
#include <utility>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include <model_path.h>

#include "audio_codec.h"

class AudioEngine {
public:
    virtual ~AudioEngine() = default;
    void SetOutputBufferProvider(std::function<std::vector<int16_t>()> provider) {
        output_buffer_provider_ = std::move(provider);
    }

    virtual bool Initialize(AudioCodec* codec, int frame_duration_ms, srmodel_list_t* models_list) = 0;
    virtual void Feed(std::vector<int16_t>&& data) = 0;

    virtual void EnableWakeWordDetection(bool enable) = 0;
    virtual void EnableVoiceProcessing(bool enable) = 0;
    virtual void EnableDeviceAec(bool enable) = 0;

    virtual bool HasWakeWord() const = 0;
    virtual bool IsWakeWordDetectionEnabled() const = 0;
    virtual bool IsVoiceProcessingEnabled() const = 0;
    virtual bool IsAfeWakeWord() const = 0;
    virtual std::vector<std::string> GetWakeWords() const = 0;
    virtual size_t GetFeedSize() const = 0;

    virtual void OnWakeWordDetected(std::function<void(const std::string& wake_word)> callback) = 0;
    virtual void OnOutput(std::function<void(std::vector<int16_t>&& data)> callback) = 0;
    virtual void OnVadStateChange(std::function<void(bool speaking)> callback) = 0;

    virtual void EncodeWakeWordData() = 0;
    virtual bool GetWakeWordOpus(std::vector<uint8_t>& opus) = 0;
    virtual const std::string& GetLastDetectedWakeWord() const = 0;

protected:
    // Reuse the exact full-frame buffer where possible; copy partial frames
    // into a recycled buffer and compact the remainder once per feed.
    void EmitOutputFrames(std::vector<int16_t>& buffer, size_t frame_samples,
                          const std::function<void(std::vector<int16_t>&&)>& callback) {
        if (!frame_samples || !callback) return;
        size_t consumed = 0;
        while (buffer.size() - consumed >= frame_samples) {
            if (consumed == 0 && buffer.size() == frame_samples) {
                callback(std::move(buffer));
                buffer = TakeOutputBuffer();
                buffer.reserve(frame_samples);
                return;
            }
            auto frame = TakeOutputBuffer();
            frame.assign(buffer.begin() + consumed, buffer.begin() + consumed + frame_samples);
            callback(std::move(frame));
            consumed += frame_samples;
        }
        if (consumed) buffer.erase(buffer.begin(), buffer.begin() + consumed);
    }
private:
    std::vector<int16_t> TakeOutputBuffer() {
        return output_buffer_provider_ ? output_buffer_provider_() : std::vector<int16_t>{};
    }
    std::function<std::vector<int16_t>()> output_buffer_provider_;
};

#endif

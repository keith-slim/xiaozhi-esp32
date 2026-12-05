#pragma once
#include <cstddef>
#include <cstdint>
#include "esp_audio_types.h"
#include "esp_opus_dec.h"

// One decoder implementation for ordinary speech and cached speech.
// Each stream owns its decoder state; no cache packet reaches the speaker.
inline auto OpenOpusFrameDecoder(int rate, int duration, void** decoder) {
    esp_opus_dec_cfg_t config = {
        .sample_rate = static_cast<uint32_t>(rate),
        .channel = ESP_AUDIO_MONO,
        .frame_duration = static_cast<esp_opus_dec_frame_duration_t>(AS_OPUS_GET_FRAME_DRU_ENUM(duration)),
        .self_delimited = false,
    };
    return esp_opus_dec_open(&config, sizeof(config), decoder);
}

inline bool DecodeOpusFrame(void* decoder, uint8_t* payload, size_t bytes,
                            int16_t* pcm, size_t capacity, size_t& samples, int& error) {
    samples = 0;
    error = 0;
    if (!decoder || !payload || !bytes || !pcm || !capacity) return false;
    esp_audio_dec_in_raw_t in = {
        .buffer = payload,
        .len = static_cast<uint32_t>(bytes),
        .consumed = 0,
        .frame_recover = ESP_AUDIO_DEC_RECOVERY_NONE,
    };
    esp_audio_dec_out_frame_t out = {
        .buffer = reinterpret_cast<uint8_t*>(pcm),
        .len = static_cast<uint32_t>(capacity * sizeof(int16_t)),
        .decoded_size = 0,
    };
    esp_audio_dec_info_t info = {};
    const auto ret = esp_opus_dec_decode(decoder, &in, &out, &info);
    error = static_cast<int>(ret);
    if (ret != ESP_AUDIO_ERR_OK || !out.decoded_size ||
        out.decoded_size > capacity * sizeof(int16_t) ||
        out.decoded_size % sizeof(int16_t)) return false;
    samples = out.decoded_size / sizeof(int16_t);
    return true;
}

#pragma once

// Bound formats supplied by either transport before allocating a PCM frame.
constexpr bool IsOpusDecodeFormatSupported(int sample_rate, int frame_duration_ms) {
    const bool valid_rate = sample_rate == 8000 || sample_rate == 12000 ||
                            sample_rate == 16000 || sample_rate == 24000 ||
                            sample_rate == 48000;
    const bool valid_duration = frame_duration_ms == 5 || frame_duration_ms == 10 ||
                                frame_duration_ms == 20 || frame_duration_ms == 40 ||
                                frame_duration_ms == 60 || frame_duration_ms == 80 ||
                                frame_duration_ms == 100 || frame_duration_ms == 120;
    return valid_rate && valid_duration;
}

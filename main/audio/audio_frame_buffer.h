#pragma once
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

// The producer owns the assembly buffer. The consumer takes each full
// frame, and the provider returns an empty reusable vector or a new one.
// Retain the partial tail exactly; compact it only once per feed.
template<class TakeBuffer, class Output>
void EmitAudioFrames(std::vector<int16_t>& buffer, size_t frame_samples,
                     TakeBuffer take_buffer, Output&& output) {
    if (!frame_samples) return;
    size_t consumed = 0;
    while (buffer.size() - consumed >= frame_samples) {
        if (consumed == 0 && buffer.size() == frame_samples) {
            output(std::move(buffer));
            buffer = take_buffer();
            buffer.reserve(frame_samples);
            return;
        }
        auto frame = take_buffer();
        frame.assign(buffer.begin() + consumed, buffer.begin() + consumed + frame_samples);
        output(std::move(frame));
        consumed += frame_samples;
    }
    if (consumed) buffer.erase(buffer.begin(), buffer.begin() + consumed);
}

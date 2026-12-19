#pragma once
#include <cstddef>
#include <cstdint>

namespace wake_reply {
// A drain notification is not proof that PCM reached the codec: resetting
// the decoder also drains the queue. Bind completion to the accepted PCM
// and its playback generation, not to the queue's empty state alone.
struct PlaybackReceipt {
    uint32_t generation = 0;
    size_t samples = 0;
    constexpr bool Completed(uint32_t current_generation, size_t output_samples,
                             bool drained) const {
        return samples != 0 && generation == current_generation &&
               output_samples == samples && drained;
    }
};
} // namespace wake_reply

#include "../main/audio/engines/afe_aec_policy.h"

// Exhaustively verify that the only changed state is microWakeWord standby.
// This covers WakeNet/fallback, no detector, voice-only and overlapping modes.
constexpr bool CheckPolicy() {
    for (int flags = 0; flags < 16; ++flags) {
        const bool wake = (flags & 1) != 0;
        const bool micro = (flags & 2) != 0;
        const bool voice = (flags & 4) != 0;
        const bool device_aec = (flags & 8) != 0;
        const bool previous = wake || (device_aec && voice);
        const bool expected = (wake && micro && !voice) ? false : previous;
        if (afe_audio_policy::ShouldEnableAec(wake, micro, voice, device_aec) != expected) {
            return false;
        }
    }
    return true;
}
static_assert(CheckPolicy(), "Unexpected AFE AEC state change");
int main() { return CheckPolicy() ? 0 : 1; }

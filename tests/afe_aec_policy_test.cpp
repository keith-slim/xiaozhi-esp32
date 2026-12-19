#include "../main/audio/engines/afe_aec_policy.h"

// All 32 combinations: AEC bypass only during actual micro-only standby.
constexpr bool CheckPolicy() {
    for (int flags = 0; flags < 32; ++flags) {
        const bool wake = (flags & 1) != 0;
        const bool micro = (flags & 2) != 0;
        const bool voice = (flags & 4) != 0;
        const bool device_aec = (flags & 8) != 0;
        const bool standby = (flags & 16) != 0;
        const bool previous = wake || (device_aec && voice);
        const bool expected = (wake && micro && !voice && standby) ? false : previous;
        if (afe_audio_policy::ShouldEnableAec(wake, micro, voice, device_aec, standby) != expected)
            return false;
    }
    return true;
}
static_assert(CheckPolicy(), "Unexpected AFE AEC state change");
int main() { return CheckPolicy() ? 0 : 1; }

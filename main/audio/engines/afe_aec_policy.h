#pragma once

namespace afe_audio_policy {

// Only microWakeWord-exclusive standby changes from the previous policy.
// When voice processing is also active, preserve its existing AEC behavior.
constexpr bool ShouldEnableAec(bool wake_enabled, bool micro_active,
                               bool voice_enabled, bool device_aec_enabled) {
    return (wake_enabled && (!micro_active || voice_enabled)) ||
           (device_aec_enabled && voice_enabled);
}

}  // namespace afe_audio_policy

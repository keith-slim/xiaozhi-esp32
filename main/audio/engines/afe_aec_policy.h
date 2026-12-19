#pragma once

namespace afe_audio_policy {

// Preserve the pre-change AEC policy except when explicitly in idle
// standby with only microWakeWord listening, not when the device speaks.
constexpr bool ShouldEnableAec(bool wake_enabled, bool micro_active,
                               bool voice_enabled, bool device_aec_enabled,
                               bool standby) {
    return (wake_enabled && (!micro_active || voice_enabled || !standby)) ||
           (device_aec_enabled && voice_enabled);
}

}  // namespace afe_audio_policy

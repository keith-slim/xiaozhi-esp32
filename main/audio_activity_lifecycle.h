#pragma once
#include <cstdint>
// Logical lease handle; the Application/SpeechEventSlot still owns playback.
// Event IDs match StackChan's stable EventType values, not saved settings.
enum class AudioActivityType : uint16_t {
    Greeting = 5, Conversation = 11, WakeReply = 12, Notification = 13,
    WakeReplyPreparation = 14, LowBattery = 28
};
enum class AudioActivityResult : uint8_t { Completed=1, Failed=2, Canceled=3, TimedOut=4, Skipped=5 };
struct AudioActivityToken {
    uint16_t type = 0;
    uint32_t generation = 0;
    bool external = false;
    explicit operator bool() const { return type && generation; }
};
inline constexpr uint32_t kActivityAudioOutput = 1U << 0;
inline constexpr uint32_t kActivityAudioInput = 1U << 1;
inline constexpr uint32_t kActivityLiveSession = 1U << 2;
inline constexpr uint32_t kActivitySpeech = kActivityAudioOutput | kActivityLiveSession;
inline constexpr uint32_t kActivityConversation = kActivitySpeech | kActivityAudioInput;

#pragma once
#include "speech_event_lifecycle.h"
#include <cstring>

namespace announcement {
enum class AnnouncementKind : uint8_t {
        None, Touch, Test, Startup, Morning, Bedtime, WakeWord, Timer, Snore, SleepTalk,
        DreamRemark, Monologue, MonologueTest, LowBattery, DrowsyReply, ConversationRemark, InterruptReply, WakeReply, WeatherChange
    };
struct Descriptor {
    AnnouncementKind kind;
    const char* tag;
    bool quiet_background;
};
inline constexpr Descriptor kAnnouncements[] = {
    {AnnouncementKind::Touch, "touch", false},
    {AnnouncementKind::Test, "test", false},
    {AnnouncementKind::Startup, "startup", false},
    {AnnouncementKind::Morning, "morning", false},
    {AnnouncementKind::Bedtime, "bedtime", false},
    {AnnouncementKind::WakeWord, "wake_word", false},
    {AnnouncementKind::Timer, "timer", true},
    {AnnouncementKind::Snore, "snore", true},
    {AnnouncementKind::SleepTalk, "sleep_talk", true},
    {AnnouncementKind::DreamRemark, "dream_remark", true},
    {AnnouncementKind::Monologue, "monologue", true},
    {AnnouncementKind::WeatherChange, "weather_change", true},
    {AnnouncementKind::LowBattery, "low_battery", false},
    {AnnouncementKind::DrowsyReply, "drowsy_reply", true},
    {AnnouncementKind::ConversationRemark, "conversation_remark", true},
    {AnnouncementKind::InterruptReply, "interrupt_reply", false},
    {AnnouncementKind::WakeReply, "wake_reply", false},
};

inline AnnouncementKind Parse(const char* kind) {
    if (kind) for (const auto& entry : kAnnouncements) {
        if (std::strcmp(kind, entry.tag) == 0) return entry.kind;
    }
    return AnnouncementKind::None;
}
inline const char* AnnouncementTag(AnnouncementKind kind) {
    if (kind == AnnouncementKind::MonologueTest) kind = AnnouncementKind::Monologue;
    for (const auto& entry : kAnnouncements) {
        if (entry.kind == kind) return entry.tag;
    }
    return "none";
}

inline bool IsQuietBackground(AnnouncementKind kind) {
    for (const auto& entry : kAnnouncements) {
        if (entry.kind == kind) return entry.quiet_background;
    }
    return false;
}

inline SpeechEventResult Outcome(const char* result) {
    return std::strcmp(result, "completed") == 0 ? SpeechEventResult::Completed :
        std::strcmp(result, "timeout") == 0 ? SpeechEventResult::TimedOut :
        std::strncmp(result, "canceled", 8) == 0 ? SpeechEventResult::Canceled :
        std::strncmp(result, "skipped", 7) == 0 ? SpeechEventResult::Skipped : SpeechEventResult::Failed;
}
using Slot = SpeechEventSlot<AnnouncementKind>;
} // namespace announcement

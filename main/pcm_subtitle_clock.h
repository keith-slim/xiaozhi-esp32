#pragma once
#include <atomic>
#include <cstdint>

// One PCM producer and one application consumer. The producer never waits,
// allocates, or touches the display. The latest sample position supersedes
// older positions, and the playback generation rejects canceled audio.
class PcmSubtitleClock {
public:
    struct Position { uint32_t generation = 0, played_ms = 0; };
    void Publish(uint32_t generation, uint32_t played_ms) {
        sequence_.fetch_add(1);
        generation_.store(generation);
        played_ms_.store(played_ms);
        sequence_.fetch_add(1);
    }
    bool Take(Position& out) {
        const auto before = sequence_.load();
        if ((before & 1u) || before == consumed_) return false;
        const Position snapshot{generation_.load(), played_ms_.load()};
        if (sequence_.load() != before) return false;
        consumed_ = before;
        out = snapshot;
        return true;
    }
private:
    std::atomic<uint32_t> sequence_{0}, generation_{0}, played_ms_{0};
    uint32_t consumed_ = 0; // application task only
};

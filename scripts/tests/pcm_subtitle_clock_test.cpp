#include "../../main/pcm_subtitle_clock.h"
#include <cassert>

int main() {
    PcmSubtitleClock clock;
    PcmSubtitleClock::Position pos;
    assert(!clock.Take(pos));
    clock.Publish(7, 0);
    assert(clock.Take(pos) && pos.generation == 7 && pos.played_ms == 0);
    assert(!clock.Take(pos));
    clock.Publish(7, 60);
    clock.Publish(7, 120);
    assert(clock.Take(pos) && pos.generation == 7 && pos.played_ms == 120);
    clock.Publish(8, 0);
    assert(clock.Take(pos) && pos.generation == 8 && pos.played_ms == 0);
    assert(!clock.Take(pos));
}

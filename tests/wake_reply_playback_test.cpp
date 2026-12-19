#include "../main/audio/wake_reply_playback.h"
using wake_reply::PlaybackReceipt;

constexpr PlaybackReceipt reply{5, 24000};
static_assert(reply.Completed(5, 24000, true));
static_assert(!reply.Completed(5, 0, true));       // discard before output
static_assert(!reply.Completed(5, 12000, true));   // partial output
static_assert(!reply.Completed(6, 24000, true));   // reset or different generation
static_assert(!reply.Completed(5, 24000, false)); // output still in flight
static_assert(!reply.Completed(5, 25000, true));   // not this exact PCM
static_assert(!PlaybackReceipt{}.Completed(0, 0, true));
int main() { return 0; }

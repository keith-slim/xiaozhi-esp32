#pragma once

#include <cstddef>

namespace websocket_connect_policy {

// A WebSocket connect creates a socket, lwIP/TCP state, headers and
// several lazily-initialized pthread mutexes/semaphores. Those live in
// internal RAM; starting while face tracking has drained it to a few
// KiB made semaphore creation fail mid-connect (2026-12-24 COM1 log:
// internal=3139 -> 279, "sem create failed", then a panic on the next
// attempt). A successful connect consumed roughly 7 KiB of internal
// RAM, so require a clear margin before creating anything.
inline constexpr std::size_t kMinInternalFreeBytes = 32 * 1024;
inline constexpr std::size_t kMinInternalLargestBlockBytes = 8 * 1024;
// Tracking/model first-load pressure is transient; wait briefly for it
// to settle instead of failing the conversation outright.
inline constexpr int kMemoryWaitTimeoutMs = 3000;
inline constexpr int kMemoryWaitPollMs = 50;

inline bool HasConnectMemory(std::size_t internal_free,
                             std::size_t internal_largest_block) {
    return internal_free >= kMinInternalFreeBytes &&
           internal_largest_block >= kMinInternalLargestBlockBytes;
}

}  // namespace websocket_connect_policy

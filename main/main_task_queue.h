#pragma once
#include <algorithm>
#include <cstdint>
#include <deque>
#include <functional>
#include <utility>

namespace main_task_queue {
struct Task {
    std::function<void()> callback;
    uint32_t generation = 0;
    uint32_t played_ms = 0;
    bool playback_progress = false;
};
inline constexpr size_t MaxTasks = 128;
inline constexpr size_t ReservedPlaybackTasks = 8;

// The caller owns the queue mutex. Preserve every non-progress task and
// keep start/stop in the same FIFO as subtitles and phrase boundaries.
inline bool Append(std::deque<Task>& queue, Task task, bool playback_transition) {
    if (task.playback_progress && !queue.empty() && queue.back().playback_progress &&
        queue.back().generation == task.generation) {
        queue.back().played_ms = std::max(queue.back().played_ms, task.played_ms);
        return true;
    }
    const size_t limit = MaxTasks + (playback_transition ? ReservedPlaybackTasks : 0);
    if (queue.size() >= limit) return false;
    queue.push_back(std::move(task));
    return true;
}
} // namespace main_task_queue

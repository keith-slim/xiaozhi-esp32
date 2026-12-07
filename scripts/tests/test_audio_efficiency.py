import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]

@unittest.skipUnless(shutil.which("g++"), "requires a host C++ compiler")
class AudioEfficiencyTest(unittest.TestCase):
    def test_recycler_frame_order_and_main_task_fifo(self):
        source = r"""
#include "main/audio/audio_buffer_recycler.h"
#include "main/audio/audio_frame_buffer.h"
#include "main/main_task_queue.h"
#include <cassert>
#include <memory>
#include <thread>

int main() {
    // An exact frame transfers ownership, and the next frame reuses storage.
    AudioBufferRecycler<std::vector<int16_t>, 3> pool;
    std::vector<int16_t> buffer{1,2,3,4};
    const auto* original = buffer.data();
    std::vector<std::vector<int16_t>> frames;
    auto take = [&] { return pool.Take(); };
    auto output = [&](std::vector<int16_t>&& pcm) { frames.push_back(std::move(pcm)); };
    EmitAudioFrames(buffer, 4, take, output);
    assert(frames.size() == 1 && frames[0].data() == original && buffer.empty());
    frames[0].clear();
    pool.Put(std::move(frames[0]));
    frames.clear();
    buffer = {5,6,7,8,9,10,11,12,13};
    EmitAudioFrames(buffer, 4, take, output);
    assert(frames.size() == 2 && frames[0].data() == original);
    assert((frames[0] == std::vector<int16_t>{5,6,7,8}));
    assert((frames[1] == std::vector<int16_t>{9,10,11,12}));
    assert((buffer == std::vector<int16_t>{13}));
    buffer.insert(buffer.end(), {14,15,16});
    EmitAudioFrames(buffer, 4, take, output);
    assert((frames[2] == std::vector<int16_t>{13,14,15,16}));
    assert(buffer.empty());
    // Capacity and ownership are bounded; the pool also supports packets.
    AudioBufferRecycler<std::unique_ptr<int>, 2> packets;
    packets.Put(std::make_unique<int>(1));
    packets.Put(std::make_unique<int>(2));
    packets.Put(std::make_unique<int>(3));
    assert(*packets.Take() == 2 && *packets.Take() == 1 && !packets.Take());
    // Concurrent recycling must not hand out the same active storage.
    auto exercise = [&] {
        for (int i=0; i<10000; ++i) {
            auto pcm=pool.Take();
            pcm.assign(16, static_cast<int16_t>(i));
            assert(pcm.front() == i && pcm.back() == i);
            pcm.clear();
            pool.Put(std::move(pcm));
        }
    };
    std::thread a(exercise), b(exercise); a.join(); b.join();

    // Progress only merges within the same adjacent generation.
    using namespace main_task_queue;
    std::deque<Task> q;
    std::vector<int> seen;
    auto tick = [&](uint32_t g, uint32_t ms) { return Append(q, {{},g,ms,true},false); };
    assert(tick(1,180) && tick(1,360) && tick(1,180));
    assert(q.size()==1 && q.front().played_ms==360);
    assert(Append(q,{[&]{seen.push_back(1);}},true));
    assert(tick(1,540) && tick(2,180));
    assert(Append(q,{[&]{seen.push_back(2);}},true));
    assert(q.size()==5 && q[0].played_ms==360 && q[2].played_ms==540 && q[3].generation==2);
    for(auto& t:q) if(!t.playback_progress) t.callback();
    assert((seen==std::vector<int>{1,2}));
    q.clear();
    for(size_t i=0;i<MaxTasks;++i) assert(Append(q,{[]{ }},false));
    assert(!tick(3,180));
    for(size_t i=0;i<ReservedPlaybackTasks;++i) assert(Append(q,{[]{ }},true));
    assert(!Append(q,{[]{ }},true));
}
"""
        with tempfile.TemporaryDirectory() as directory:
            filename = pathlib.Path(directory, "audio_efficiency.cc")
            binary = pathlib.Path(directory, "audio_efficiency")
            filename.write_text(source, encoding="utf-8")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-pthread", "-I", str(ROOT), str(filename), "-o", str(binary)], check=True)
            subprocess.run([str(binary)], check=True)

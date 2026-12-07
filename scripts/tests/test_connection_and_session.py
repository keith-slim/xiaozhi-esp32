import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]

STUBS = {
    "protocol.h": r"""
#pragma once
enum ListeningMode { kListeningModeAutoStop, kListeningModeManualStop, kListeningModeRealtime };
""",
    "esp_timer.h": r"""
#pragma once
#include <cstdint>
inline int64_t esp_timer_get_time() { static int64_t now=0; return ++now; }
""",
    "esp_log.h": r"""
#pragma once
template<class... Args> void TestLog(Args&&...) {}
#define ESP_LOGI(...) TestLog(__VA_ARGS__)
""",
    "audio_service.h": r"""
#pragma once
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>
struct AudioStreamPacket { unsigned id=0; };
struct PlaybackDiagnostics {
    uint32_t decoded=0, decode_failed=0, decode_stale=0, output=0;
    uint32_t decode_max_us=0, output_max_us=0, output_gap_max_ms=0;
    uint32_t decode_queued=0, pcm_queued=0;
    bool decoding=false, outputting=false;
    int64_t last_output_us=0;
};
struct AudioService {
    std::vector<unsigned> received;
    unsigned resets=0, begins=0;
    void BeginPlaybackDiagnostics() { ++begins; }
    PlaybackDiagnostics GetPlaybackDiagnostics() { return {}; }
    void ResetDecoder() { ++resets; received.clear(); }
    bool PushPacketToDecodeQueue(std::unique_ptr<AudioStreamPacket> p) {
        received.push_back(p->id); return true;
    }
};
""",
}

@unittest.skipUnless(shutil.which("g++"), "requires a host C++ compiler")
class ConnectionAndSessionTest(unittest.TestCase):
    def test_ownership_and_playback_boundaries(self):
        source = r"""
#include "main/connection_attempt.h"
#include "main/conversation_session.h"
#include "main/announcement_manager.h"
#include "main/tts_playback_controller.h"
#include <cassert>
#include <thread>

int main() {
    ConnectionAttempt attempt;
    ConnectionAttempt::Completion result;
    unsigned callbacks=0;
    assert(attempt.Begin([&](bool opened){ assert(opened); ++callbacks; }));
    assert(attempt.Busy() && !attempt.Take(result) && !attempt.Begin([](bool){}));
    std::thread worker([&] { attempt.Publish(true); });
    worker.join();
    assert(attempt.Busy() && callbacks==0);
    assert(attempt.Take(result) && result.opened && !result.canceled);
    result.continuation(result.opened);
    assert(callbacks==1 && !attempt.Busy() && !attempt.Take(result));

    // Cancellation cannot release admission or call the continuation before
    // the worker has returned, even if a successful hello races cancellation.
    assert(attempt.Begin([&](bool){ assert(false); }));
    attempt.Cancel();
    assert(attempt.CancelFlag().load() && attempt.Canceling() && attempt.Busy());
    assert(attempt.RecordError("old error"));
    assert(!attempt.Take(result) && !attempt.Begin([](bool){}));
    std::thread late([&] { attempt.Publish(true); });
    late.join();
    assert(attempt.Take(result) && result.canceled && result.opened && result.error=="old error");
    assert(attempt.Begin([](bool opened){ assert(!opened); }));
    assert(!attempt.Canceling() && !attempt.CancelFlag().load());
    attempt.Publish(false);
    assert(attempt.Take(result) && !result.opened && !result.canceled && result.error.empty());
    result.continuation(false);
    assert(!attempt.RecordError("not a connection error"));

    ConversationSession session;
    unsigned starts=0, ends=0;
    auto begin=[&]{ ++starts; return AudioActivityToken{11,42,true}; };
    assert(session.Begin(begin) && session.Begin(begin) && starts==1);
    session.result=AudioActivityResult::Failed;
    session.End(session.result,[&](AudioActivityToken t,AudioActivityResult r){
        assert(t.generation==42 && r==AudioActivityResult::Failed); ++ends;
    });
    assert(!session.activity && ends==1 && session.Begin(begin) && starts==2);
    assert(session.result==AudioActivityResult::Completed);
    session.tts_remark_session="session";
    session.normal_tts_generation=3;
    session.ConfirmRemark();
    session.ClearTtsAuthorization();
    assert(session.normal_tts_generation==0 && session.tts_remark_session.empty());
    session.OnIdle(1000,45000);
    assert(session.TakeRemark(45999,[]{return true;},false).empty());
    assert(session.TakeRemark(46000,[]{return false;},false).empty());
    assert(session.TakeRemark(46000,[]{return true;},false)=="session");
    assert(session.TakeRemark(46001,[]{return true;},false).empty());

    using namespace announcement;
    for (const auto& d:kAnnouncements) {
        assert(Parse(d.tag)==d.kind && std::strcmp(AnnouncementTag(d.kind),d.tag)==0);
        assert(IsQuietBackground(d.kind)==d.quiet_background);
    }
    assert(Parse("unknown")==AnnouncementKind::None);
    assert(std::strcmp(AnnouncementTag(AnnouncementKind::MonologueTest),"monologue")==0);
    assert(Outcome("completed")==SpeechEventResult::Completed);
    assert(Outcome("timeout")==SpeechEventResult::TimedOut);
    assert(Outcome("canceled_connection")==SpeechEventResult::Canceled);
    assert(Outcome("skipped_no_recent_conversation")==SpeechEventResult::Skipped);
    assert(Outcome("no_audio")==SpeechEventResult::Failed);

    AudioService audio;
    TtsPlaybackController tts(audio);
    bool speaking=false;
    auto is_speaking=[&]{return speaking;};
    auto start=[&]{speaking=true; return true;};
    auto push=[&](unsigned id){
        auto p=std::make_unique<AudioStreamPacket>(); p->id=id;
        tts.Receive(std::move(p),is_speaking);
    };
    push(99); assert(audio.received.empty());
    tts.Prepare();
    for(unsigned i=0;i<17;++i) push(i);
    assert(audio.received.empty());
    tts.Activate([]{return false;},is_speaking,start);
    assert(audio.resets==1 && audio.received.size()==16);
    for(unsigned i=0;i<16;++i) assert(audio.received[i]==i);
    push(17); assert(audio.received.back()==17);
    speaking=false;
    tts.Prepare(); push(100);
    tts.Activate([]{return true;},is_speaking,start);
    assert(!speaking && audio.resets==1 && audio.received.back()==17);
    tts.Prepare(); push(101);
    tts.Activate([]{return false;},is_speaking,[]{return false;});
    assert(audio.resets==1 && audio.received.back()==17);
    tts.Prepare(); push(102); tts.Clear();
    tts.Activate([]{return false;},is_speaking,start);
    assert(audio.resets==2 && audio.received.empty());
}
"""
        with tempfile.TemporaryDirectory() as directory:
            temp = pathlib.Path(directory)
            for name, content in STUBS.items():
                (temp / name).write_text(content, encoding="utf-8")
            filename = temp / "connection_and_session.cc"
            binary = temp / "connection_and_session"
            filename.write_text(source, encoding="utf-8")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-pthread",
                            "-I", str(temp), "-I", str(ROOT), str(filename), "-o", str(binary)],
                           check=True)
            subprocess.run([str(binary)], check=True)

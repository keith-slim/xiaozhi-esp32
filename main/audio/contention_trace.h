#pragma once
#include <cstddef>
#include <cstdint>
#include <esp_timer.h>

// Optional diagnostic hooks supplied by the StackChan firmware, not a
// dependency on its board implementation. No hooks on other boards.
extern "C" bool stackchan_contention_active() __attribute__((weak));
extern "C" void stackchan_contention_record(unsigned kind, int64_t start_us,
    int64_t end_us, size_t bytes, int error, int state) __attribute__((weak));

namespace stackchan::contention {
enum class Kind : unsigned { Mic, Encode, Decode, Output, Tx, Rx, Rtp, Wait, Count };
inline int64_t Begin() {
    return stackchan_contention_active && stackchan_contention_active()
        ? esp_timer_get_time() : -1;
}
inline void Record(Kind kind, int64_t start, int64_t end, size_t bytes=0,
                   int error=0, int state=-1) {
    if (start >= 0 && stackchan_contention_record)
        stackchan_contention_record(static_cast<unsigned>(kind), start, end, bytes, error, state);
}
class Scope {
public:
    explicit Scope(Kind kind) : kind_(kind), start_(Begin()) {}
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
    ~Scope() { Finish(0, 1); }
    void Finish(size_t bytes=0, int error=0) {
        if (start_ < 0) return;
        Record(kind_, start_, esp_timer_get_time(), bytes, error);
        start_ = -1;
    }
private:
    Kind kind_;
    int64_t start_;
};
template<class Send> bool MeasureSend(size_t bytes, Send&& send) {
    Scope scope(Kind::Tx);
    const bool ok=send();
    scope.Finish(ok ? bytes : 0, ok ? 0 : 1);
    return ok;
}
} // namespace stackchan::contention

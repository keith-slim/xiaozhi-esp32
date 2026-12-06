#pragma once
#include <algorithm>
#include <cstdint>

// Main-event-task policy only. Protocol and Wi-Fi remain their actual owners.
// The original retry timing and cancellation rules are preserved.
class NetworkManager {
public:
    bool Connected() const { return connected_; }
    void SetConnected(bool connected) { connected_ = connected; }
    bool ActivationRetryPending() const { return activation_retry_pending_; }
    void SetActivationRetryPending(bool pending) { activation_retry_pending_ = pending; }
    bool ReconnectPending() const { return reconnect_pending_; }
    bool ReconnectDue(int64_t now_us) const { return reconnect_pending_ && now_us >= reconnect_due_us_; }
    void ScheduleReconnect(int64_t now_us) {
        reconnect_pending_ = true;
        reconnect_attempts_ = 0;
        reconnect_due_us_ = now_us + 2000000;
    }
    void CancelReconnect() { reconnect_pending_ = false; }
    unsigned BeginAttempt() { return ++reconnect_attempts_; }
    void Reconnected() { CancelReconnect(); reconnect_attempts_ = 0; }
    unsigned RetryAfterFailure(int64_t now_us) {
        const unsigned delay_seconds = std::min(30u, 2u << std::min(reconnect_attempts_, 4u));
        reconnect_due_us_ = now_us + static_cast<int64_t>(delay_seconds) * 1000000;
        return delay_seconds;
    }
private:
    bool connected_ = false;
    bool activation_retry_pending_ = false;
    bool reconnect_pending_ = false;
    unsigned reconnect_attempts_ = 0;
    int64_t reconnect_due_us_ = 0;
};

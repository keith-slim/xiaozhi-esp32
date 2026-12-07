#ifndef _WEBSOCKET_PROTOCOL_H_
#define _WEBSOCKET_PROTOCOL_H_


#include "protocol.h"

#include <web_socket.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <atomic>
#include <mutex>

#define WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT (1 << 0)

class WebsocketProtocol : public Protocol {
public:
    WebsocketProtocol();
    ~WebsocketProtocol();

    bool Start() override;
    bool SendAudio(std::unique_ptr<AudioStreamPacket> packet) override;
    bool SendAudioRetained(std::unique_ptr<AudioStreamPacket>& packet) override;
    bool OpenAudioChannel() override;
    // Automatic recovery does not raise a user-facing error for each retry.
    bool ReconnectAudioChannel();
    bool OpenForWakeReply(const std::atomic<bool>& cancel);
    // Called on the application task, before preparing a separate speech-only socket.
    bool HasTransport() const { return websocket_ != nullptr; }
    bool HasConnectedTransport() const { return websocket_ && websocket_->IsConnected(); }
    void CloseAudioChannel(bool send_goodbye = true) override;
    bool IsAudioChannelOpened() const override;
    unsigned connection_generation() const override {
        return websocket_generation_.load(std::memory_order_relaxed);
    }
    unsigned callback_generation() const override {
        return callback_generation_.load(std::memory_order_relaxed);
    }

private:
    EventGroupHandle_t event_group_handle_;
    std::shared_ptr<WebSocket> websocket_;
    std::shared_ptr<std::atomic<bool>> intentional_close_;
    std::atomic<unsigned> websocket_generation_{0};
    std::atomic<unsigned> callback_generation_{0};
    std::atomic<unsigned> ready_generation_{0};
    std::mutex hello_mutex_;
    bool report_connect_errors_ = true;
    int version_ = 1;

    bool OpenAudioChannelInternal(bool report_errors, const std::atomic<bool>* cancel = nullptr);

    void DiscardFailedAttempt(unsigned generation);
    void ParseServerHello(const cJSON* root, unsigned generation);
    bool SendText(const std::string& text) override;
    std::string GetHelloMessage();
};

#endif

#ifndef _WEBSOCKET_PROTOCOL_H_
#define _WEBSOCKET_PROTOCOL_H_


#include "protocol.h"

#include <web_socket.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <atomic>
#include <mutex>

#define WEBSOCKET_PROTOCOL_SERVER_HELLO_EVENT (1 << 0)
#define WEBSOCKET_PROTOCOL_CANCEL_OPEN_EVENT (1 << 1)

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
    // Only the connection worker calls this; the main task may signal cancellation.
    bool OpenCancelable(bool report_errors, const std::atomic<bool>& cancel);
    void WakeOpenWait();
    // Called on the application task, before preparing a separate speech-only socket.
    bool HasTransport() const { return static_cast<bool>(SocketSnapshot()); }
    bool HasConnectedTransport() const { auto socket = SocketSnapshot(); return socket && socket->IsConnected(); }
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
    // Socket publication is synchronized; never hold this lock across I/O.
    mutable std::mutex socket_mutex_;
    std::shared_ptr<WebSocket> websocket_;
    std::shared_ptr<WebSocket> SocketSnapshot() const;
    std::shared_ptr<WebSocket> ExchangeSocket(std::shared_ptr<WebSocket> socket);
    std::shared_ptr<std::atomic<bool>> intentional_close_;
    std::atomic<unsigned> websocket_generation_{0};
    std::atomic<unsigned> callback_generation_{0};
    std::atomic<unsigned> ready_generation_{0};
    std::mutex hello_mutex_;
    std::atomic<bool> report_connect_errors_{true};
    std::atomic<int> version_{1};

    bool OpenAudioChannelInternal(bool report_errors, const std::atomic<bool>* cancel = nullptr,
                                  bool wake_reply = false);

    void DiscardFailedAttempt(unsigned generation);
    void ParseServerHello(const cJSON* root, unsigned generation);
    bool SendText(const std::string& text) override;
    std::string GetHelloMessage();
};

#endif

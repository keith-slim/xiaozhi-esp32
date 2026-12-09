#pragma once
#include "sdkconfig.h"

#include <lvgl.h>
#include <memory>
#include <functional>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "camera.h"
#include "esp_video_init.h"
#include "jpg/image_to_jpeg.h"

struct JpegChunk {
    uint8_t* data;
    size_t len;
};

class EspVideo : public Camera {
protected:
    struct FrameBuffer {
        uint8_t* data = nullptr;
        size_t len = 0;
        uint16_t width = 0;
        uint16_t height = 0;
        v4l2_pix_fmt_t format = 0;
    } frame_;
    std::recursive_mutex capture_mutex_;
    // Reuse is opt-in for board-owned streaming buffers. The caller must
    // own frame_.data exclusively; ordinary preview/Explain is unchanged.
    // DVP exposes dequeue/requeue boundaries, not an exposure timestamp.
    // With one buffer, the last discarded buffer's requeue is the lower
    // bound for the next received frame. Never present it as exact exposure.
    struct CaptureWindow {
        int64_t queued_us = -1, dequeued_us = -1, requeued_us = -1;
        unsigned long wait_us = 0, buffer_us = 0;
        unsigned extra_discarded = 0; // actual discards in the borrowed path
    };
    bool CaptureFrame(bool preview, int discard_frames, bool reuse_aligned_frame = false,
                      CaptureWindow* window = nullptr);
    // One outstanding DMA loan at most. The board must destroy/reset it
    // before destroying the camera. Moving the token transfers QBUF duty;
    // no mutex or task-owned resource is transferred between callers.
    class BorrowedFrame {
    public:
        BorrowedFrame() = default;
        ~BorrowedFrame();
        BorrowedFrame(const BorrowedFrame&) = delete;
        BorrowedFrame& operator=(const BorrowedFrame&) = delete;
        BorrowedFrame(BorrowedFrame&& other) noexcept;
        BorrowedFrame& operator=(BorrowedFrame&& other) noexcept;
        bool Reset();
        const uint8_t* Pixels() const { return pixels_; }
        size_t Size() const { return size_; }
        uint32_t Format() const { return format_; }
    private:
        friend class EspVideo;
        EspVideo* owner_ = nullptr;
        uint32_t index_ = 0, format_ = 0;
        const uint8_t* pixels_ = nullptr;
        size_t size_ = 0;
    };
    // Call under capture_mutex_; only raw QVGA YUV422 without software
    // rotation/byte swap can be loaned. The ordinary copy path is unchanged.
    bool CanBorrowCapture() const;
    bool BorrowCaptureFrame(int discard_frames, int64_t max_queue_age_us,
                            BorrowedFrame& out, CaptureWindow& window);
    bool CaptureBufferBorrowed() const { return borrowed_; }
    size_t CaptureBufferCount() const { return mmap_buffers_.size(); }
    int VideoFd() const { return capture_disabled_ ? -1 : video_fd_; }
    bool CaptureRecoveryPending() const { return recovery_pending_.load(std::memory_order_acquire); }
    // Called by the board in idle state, holding its camera/storage lease.
    // Restarts the existing capture stream, without programming sensor format.
    int RecoverCapture();
    // Board owns the storage/camera lease; callbacks run with capture_mutex_.
    // Returns -ENOTRECOVERABLE if the old stream cannot be restored.
    int ReconfigureCapture(int width, int height, const std::function<int()>& select,
                           const std::function<int()>& restore_controls);

private:
    v4l2_pix_fmt_t sensor_format_ = 0;
#ifdef CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
    uint16_t sensor_width_ = 0;
    uint16_t sensor_height_ = 0;
#endif  // CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
    int video_fd_ = -1;
    bool streaming_on_ = false;
    bool video_initialized_ = false;
    bool buffers_requested_ = false;
    bool capture_started_ = false;
    bool capture_disabled_ = false;
    bool dvp_double_buffer_ = false; // board opt-in, QVGA only
    bool recovery_enabled_ = false; // opt-in with finite frame timeout
    std::atomic<bool> recovery_pending_{false};
    unsigned consecutive_capture_errors_ = 0, recovery_attempts_ = 0;
    struct MmapBuffer {
        void* start = nullptr;
        size_t length = 0;
        int64_t queued_us = -1;
    };
    bool borrowed_ = false;
    uint32_t borrowed_index_ = 0;
    bool ReturnBorrowedCapture(uint32_t index);
    void ConfirmCapture();
    std::vector<MmapBuffer> mmap_buffers_;
    bool AllocateAndStartCapture(uint32_t count);
    bool StartCaptureForDimensions(uint32_t count, uint32_t width, uint32_t height);
    bool ReleaseCaptureBuffers();
    void ShutdownCapture();
    void NoteCaptureFailure(bool buffer_return);
    bool ReturnCaptureBuffer(struct v4l2_buffer& buf);
    void UpdateFrameDimensions(uint32_t width, uint32_t height);
    std::string explain_url_;
    std::string explain_token_;
    std::thread encoder_thread_;

public:
    // Optional board hook after opening the device, before format/buffer setup.
    using BeforeBuffers = bool (*)(int fd);
    // A zero timeout preserves the vendor default for existing boards.
    EspVideo(const esp_video_init_config_t& config, BeforeBuffers before_buffers = nullptr,
             unsigned frame_timeout_ms = 0, bool dvp_double_buffer = false);
    ~EspVideo() override;

    virtual void SetExplainUrl(const std::string& url, const std::string& token);
    virtual bool Capture();
    // 翻转控制函数
    virtual bool SetHMirror(bool enabled) override;
    virtual bool SetVFlip(bool enabled) override;
    virtual std::expected<std::string, std::string> Explain(const std::string& question) override;
};

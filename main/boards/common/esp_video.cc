#include "sdkconfig.h"

#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/param.h>
#include <sys/time.h>
#include <unistd.h>
#include <cstdio>
#include <cstring>
#include <exception>

#include "esp_imgfx_color_convert.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "linux/videodev2.h"
#if __has_include("esp_video_ioctl.h")
#include "esp_video_ioctl.h"
#endif

#include "board.h"
#include "display.h"
#include "esp_jpeg_common.h"
#include "esp_video.h"
#include <utility>
#include "jpg/image_to_jpeg.h"
#include "jpg/jpeg_to_image.h"
#include "lvgl_display.h"
#include "mcp_server.h"
#include "system_info.h"

#ifdef CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE
#undef LOG_LOCAL_LEVEL
#define LOG_LOCAL_LEVEL MAX(CONFIG_LOG_DEFAULT_LEVEL, ESP_LOG_DEBUG)
#endif                // CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE
#include <esp_log.h>  // should be after LOCAL_LOG_LEVEL definition

#ifdef CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
#ifdef CONFIG_IDF_TARGET_ESP32P4
#include "driver/ppa.h"
#if defined(CONFIG_XIAOZHI_CAMERA_IMAGE_ROTATION_ANGLE_90)
#define IMAGE_ROTATION_ANGLE (PPA_SRM_ROTATION_ANGLE_270)
#elif defined(CONFIG_XIAOZHI_CAMERA_IMAGE_ROTATION_ANGLE_270)
#define IMAGE_ROTATION_ANGLE (PPA_SRM_ROTATION_ANGLE_90)
#else
#error "CONFIG_XIAOZHI_CAMERA_IMAGE_ROTATION_ANGLE is not set"
#endif  // angle
#else   // target
#include "esp_imgfx_rotate.h"
#if defined(CONFIG_XIAOZHI_CAMERA_IMAGE_ROTATION_ANGLE_90)
#define IMAGE_ROTATION_ANGLE (90)
#elif defined(CONFIG_XIAOZHI_CAMERA_IMAGE_ROTATION_ANGLE_270)
#define IMAGE_ROTATION_ANGLE (270)
#else
#error "CONFIG_XIAOZHI_CAMERA_IMAGE_ROTATION_ANGLE is not set"
#endif  // angle
#endif  // target
#endif  // CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE

#define TAG "EspVideo"

#if CONFIG_XIAOZHI_CAMERA_MIRROR_CONFIGURED
#if CONFIG_XIAOZHI_CAMERA_HMIRROR
static constexpr bool kConfiguredHMirror = true;
#else
static constexpr bool kConfiguredHMirror = false;
#endif
#if CONFIG_XIAOZHI_CAMERA_VFLIP
static constexpr bool kConfiguredVFlip = true;
#else
static constexpr bool kConfiguredVFlip = false;
#endif
#endif

#if defined(CONFIG_CAMERA_SENSOR_SWAP_PIXEL_BYTE_ORDER) || \
    defined(CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP)
#pragma message( \
    "CAMERA_SENSOR_SWAP_PIXEL_BYTE_ORDER or CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP is enabled; verify YUV422 image integrity")
#endif

#if CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE
#define CAM_PRINT_FOURCC(pixelformat)       \
    char fourcc[5];                         \
    fourcc[0] = pixelformat & 0xFF;         \
    fourcc[1] = (pixelformat >> 8) & 0xFF;  \
    fourcc[2] = (pixelformat >> 16) & 0xFF; \
    fourcc[3] = (pixelformat >> 24) & 0xFF; \
    fourcc[4] = '\0';                       \
    ESP_LOGD(TAG, "FOURCC: '%c%c%c%c'", fourcc[0], fourcc[1], fourcc[2], fourcc[3]);

// for compatibility with old esp_video version
#ifndef MAP_FAILED
#define MAP_FAILED nullptr
#endif

__attribute__((weak)) esp_err_t esp_video_deinit(void) { return ESP_ERR_NOT_SUPPORTED; }
// end of for compatibility with old esp_video version

static void log_available_video_devices() {
    for (int i = 0; i < 50; i++) {
        char path[16];
        snprintf(path, sizeof(path), "/dev/video%d", i);
        int fd = open(path, O_RDONLY);
        if (fd >= 0) {
            ESP_LOGD(TAG, "found video device: %s", path);
            close(fd);
        }
    }
}
#else
#define CAM_PRINT_FOURCC(pixelformat) (void)0;
#endif  // CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE

EspVideo::EspVideo(const esp_video_init_config_t& config, BeforeBuffers before_buffers,
                   unsigned frame_timeout_ms, bool dvp_double_buffer) {
    if (esp_video_init(&config) != ESP_OK) {
        ESP_LOGE(TAG, "esp_video_init failed");
        return;
    }
    video_initialized_ = true;
    recovery_enabled_ = frame_timeout_ms != 0;

#ifdef CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE
    esp_log_level_set(TAG, ESP_LOG_DEBUG);
#endif  // CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE

    const char* video_device_name = nullptr;

    if (false) { /* 用于构建 else if */
    }
#if CONFIG_ESP_VIDEO_ENABLE_MIPI_CSI_VIDEO_DEVICE
    else if (config.csi != nullptr) {
        video_device_name = ESP_VIDEO_MIPI_CSI_DEVICE_NAME;
    }
#endif
#if CONFIG_ESP_VIDEO_ENABLE_DVP_VIDEO_DEVICE
    else if (config.dvp != nullptr) {
        video_device_name = ESP_VIDEO_DVP_DEVICE_NAME;
    }
#endif
#if CONFIG_ESP_VIDEO_ENABLE_HW_JPEG_VIDEO_DEVICE
    else if (config.jpeg != nullptr) {
        video_device_name = ESP_VIDEO_JPEG_DEVICE_NAME;
    }
#endif
#if CONFIG_ESP_VIDEO_ENABLE_SPI_VIDEO_DEVICE
    else if (config.spi != nullptr) {
        video_device_name = ESP_VIDEO_SPI_DEVICE_NAME;
    }
#endif
#if CONFIG_ESP_VIDEO_ENABLE_USB_UVC_VIDEO_DEVICE
    else if (config.usb_uvc != nullptr) {
        video_device_name = ESP_VIDEO_USB_UVC_DEVICE_NAME(0);
    }
#endif

    if (video_device_name == nullptr) {
        ESP_LOGE(TAG, "no video device is enabled");
        ShutdownCapture();
        return;
    }

#if CONFIG_ESP_VIDEO_ENABLE_DVP_VIDEO_DEVICE
    dvp_double_buffer_ = dvp_double_buffer &&
        strcmp(video_device_name, ESP_VIDEO_DVP_DEVICE_NAME) == 0;
#else
    (void)dvp_double_buffer;
#endif
    video_fd_ = open(video_device_name, O_RDWR);

    if (video_fd_ < 0) {
        ESP_LOGE(TAG, "open %s failed, errno=%d(%s)", video_device_name, errno, strerror(errno));
#if CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE
        log_available_video_devices();
#endif  // CONFIG_XIAOZHI_ENABLE_CAMERA_DEBUG_MODE
        ShutdownCapture();
        return;
    }

    if (frame_timeout_ms) {
#if defined(VIDIOC_S_DQBUF_TIMEOUT)
        struct timeval timeout = {};
        timeout.tv_sec = frame_timeout_ms / 1000;
        timeout.tv_usec = (frame_timeout_ms % 1000) * 1000;
        if (ioctl(video_fd_, VIDIOC_S_DQBUF_TIMEOUT, &timeout) != 0) {
            ESP_LOGE(TAG, "[CAMERA_FAULT] set frame timeout failed errno=%d", errno);
            ShutdownCapture();
            return;
        }
#else
        ESP_LOGE(TAG, "[CAMERA_FAULT] finite frame timeout not supported");
        ShutdownCapture();
        return;
#endif
    }

    struct v4l2_capability cap = {};
    if (ioctl(video_fd_, VIDIOC_QUERYCAP, &cap) != 0) {
        ESP_LOGE(TAG, "VIDIOC_QUERYCAP failed, errno=%d(%s)", errno, strerror(errno));
        ShutdownCapture();
        return;
    }

    ESP_LOGD(TAG,
             "VIDIOC_QUERYCAP: driver=%s, card=%s, bus_info=%s, version=0x%08lx, "
             "capabilities=0x%08lx, device_caps=0x%08lx",
             cap.driver, cap.card, cap.bus_info, cap.version, cap.capabilities, cap.device_caps);

    if (before_buffers && !before_buffers(video_fd_)) {
        ESP_LOGE(TAG, "Board camera format initialization failed; refusing capture");
        ShutdownCapture();
        return;
    }

    struct v4l2_format format = {};
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(video_fd_, VIDIOC_G_FMT, &format) != 0) {
        ESP_LOGE(TAG, "VIDIOC_G_FMT failed, errno=%d(%s)", errno, strerror(errno));
        ShutdownCapture();
        return;
    }
    ESP_LOGD(TAG, "VIDIOC_G_FMT: pixelformat=0x%08lx, width=%ld, height=%ld",
             format.fmt.pix.pixelformat, format.fmt.pix.width, format.fmt.pix.height);
    CAM_PRINT_FOURCC(format.fmt.pix.pixelformat);

    struct v4l2_format setformat = {};
    setformat.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
#ifdef CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
    sensor_width_ = format.fmt.pix.width;
    sensor_height_ = format.fmt.pix.height;
#endif  // CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
    setformat.fmt.pix.width = format.fmt.pix.width;
    setformat.fmt.pix.height = format.fmt.pix.height;

    struct v4l2_fmtdesc fmtdesc = {};
    fmtdesc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmtdesc.index = 0;
    uint32_t best_fmt = 0;
    int best_rank = 1 << 30;  // large number

    // esp_video 2.x uses the packed YUYV/UYVY FOURCC values. Keep YUV422P
    // for compatibility with esp_video 1.x, where it was used for YUYV data.
#if defined(CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE) && defined(CONFIG_SOC_PPA_SUPPORTED)
    auto get_rank = [](uint32_t fmt) -> int {
        switch (fmt) {
            case V4L2_PIX_FMT_RGB24:
                return 0;
            case V4L2_PIX_FMT_RGB565:
            case V4L2_PIX_FMT_RGB565X:  // byte-swapped to RGB565 in Capture()
                return 1;
#ifdef CONFIG_XIAOZHI_ENABLE_HARDWARE_JPEG_ENCODER
            case V4L2_PIX_FMT_YUV420:  // 软件 JPEG 编码器不支持 YUV420 格式
                return 2;
#endif  // CONFIG_XIAOZHI_ENABLE_HARDWARE_JPEG_ENCODER
            case V4L2_PIX_FMT_YUYV:
            case V4L2_PIX_FMT_UYVY:
                return 3;
            case V4L2_PIX_FMT_GREY:
            case V4L2_PIX_FMT_YUV422P:
            default:
                return 1 << 29;  // unsupported
        }
    };
#else
    auto get_rank = [](uint32_t fmt) -> int {
        switch (fmt) {
            case V4L2_PIX_FMT_YUYV:
            case V4L2_PIX_FMT_UYVY:
            case V4L2_PIX_FMT_YUV422P:
                return 10;
            case V4L2_PIX_FMT_RGB565:
            case V4L2_PIX_FMT_RGB565X:  // byte-swapped to RGB565 in Capture()
                return 11;
            case V4L2_PIX_FMT_RGB24:
                return 12;
#ifdef CONFIG_XIAOZHI_ENABLE_HARDWARE_JPEG_ENCODER
            case V4L2_PIX_FMT_YUV420:
                return 13;
#endif  // CONFIG_XIAOZHI_ENABLE_HARDWARE_JPEG_ENCODER
#ifdef CONFIG_XIAOZHI_CAMERA_ALLOW_JPEG_INPUT
            case V4L2_PIX_FMT_JPEG:
                return 5;
#endif  // CONFIG_XIAOZHI_CAMERA_ALLOW_JPEG_INPUT
            case V4L2_PIX_FMT_GREY:
                return 20;
            default:
                return 1 << 29;  // unsupported
        }
    };
#endif
    while (ioctl(video_fd_, VIDIOC_ENUM_FMT, &fmtdesc) == 0) {
        ESP_LOGD(TAG, "VIDIOC_ENUM_FMT: pixelformat=0x%08lx, description=%s", fmtdesc.pixelformat,
                 fmtdesc.description);
        CAM_PRINT_FOURCC(fmtdesc.pixelformat);
        int rank = get_rank(fmtdesc.pixelformat);
        if (rank < best_rank) {
            best_rank = rank;
            best_fmt = fmtdesc.pixelformat;
        }
        fmtdesc.index++;
    }
    if (best_rank < (1 << 29)) {
        setformat.fmt.pix.pixelformat = best_fmt;
        sensor_format_ = best_fmt;
    }

    if (!setformat.fmt.pix.pixelformat) {
        ESP_LOGE(TAG, "no supported pixel format found");
        ShutdownCapture();
        return;
    }

    ESP_LOGD(TAG, "selected pixel format: 0x%08lx", setformat.fmt.pix.pixelformat);

    if (ioctl(video_fd_, VIDIOC_S_FMT, &setformat) != 0) {
        ESP_LOGE(TAG, "VIDIOC_S_FMT failed, errno=%d(%s)", errno, strerror(errno));
        ShutdownCapture();
        return;
    }

#if CONFIG_XIAOZHI_CAMERA_MIRROR_CONFIGURED
    SetHMirror(kConfiguredHMirror);
    SetVFlip(kConfiguredVFlip);
#endif

    UpdateFrameDimensions(setformat.fmt.pix.width, setformat.fmt.pix.height);
    const uint32_t count = strcmp(video_device_name, ESP_VIDEO_MIPI_CSI_DEVICE_NAME) == 0 ? 2 : 1;
    if (!StartCaptureForDimensions(count, setformat.fmt.pix.width, setformat.fmt.pix.height)) {
        ShutdownCapture();
        return;
    }

#ifdef CONFIG_ESP_VIDEO_ENABLE_ISP_VIDEO_DEVICE
    // 当启用 ISP 时，ISP 需要一些照片来初始化参数，因此开启后后台拍摄5s照片并丢弃
    xTaskCreate(
        [](void* arg) {
            EspVideo* self = static_cast<EspVideo*>(arg);
            uint16_t capture_count = 0;
            TickType_t start = xTaskGetTickCount();
            TickType_t duration = 5000 / portTICK_PERIOD_MS;  // 5s
            while ((xTaskGetTickCount() - start) < duration) {
                struct v4l2_buffer buf = {};
                buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                buf.memory = V4L2_MEMORY_MMAP;
                if (ioctl(self->video_fd_, VIDIOC_DQBUF, &buf) != 0) {
                    ESP_LOGE(TAG, "VIDIOC_DQBUF failed during init");
                    vTaskDelay(10 / portTICK_PERIOD_MS);
                    continue;
                }
                if (ioctl(self->video_fd_, VIDIOC_QBUF, &buf) != 0) {
                    ESP_LOGE(TAG, "VIDIOC_QBUF failed during init");
                }
                capture_count++;
            }
            ESP_LOGI(TAG, "Camera init success, captured %d frames in %lums", capture_count,
                     (unsigned long)((xTaskGetTickCount() - start) * portTICK_PERIOD_MS));
            self->streaming_on_ = true;
            vTaskDelete(NULL);
        },
        "CameraInitTask", 4096, this, 5, nullptr);
#else
    ESP_LOGI(TAG, "Camera init success");
    streaming_on_ = true;
#endif  // CONFIG_ESP_VIDEO_ENABLE_ISP_VIDEO_DEVICE
}

void EspVideo::UpdateFrameDimensions(uint32_t width, uint32_t height) {
#ifdef CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
    sensor_width_ = width;
    sensor_height_ = height;
    frame_.width = height;
    frame_.height = width;
#else
    frame_.width = width;
    frame_.height = height;
#endif
}

bool EspVideo::AllocateAndStartCapture(uint32_t count) {
    struct v4l2_requestbuffers req = {};
    req.count = count;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(video_fd_, VIDIOC_REQBUFS, &req) != 0 || !req.count) {
        ESP_LOGE(TAG, "VIDIOC_REQBUFS failed");
        return false;
    }
    buffers_requested_ = true;
    mmap_buffers_.resize(req.count);
    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (ioctl(video_fd_, VIDIOC_QUERYBUF, &buf) != 0) {
            ESP_LOGE(TAG, "VIDIOC_QUERYBUF failed");
            return false;
        }
        void* start = mmap(NULL, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, video_fd_, buf.m.offset);
        if (start == MAP_FAILED || !start) {
            ESP_LOGE(TAG, "mmap failed");
            return false;
        }
        mmap_buffers_[i] = {start, buf.length};
        const auto queued = esp_timer_get_time();
        if (ioctl(video_fd_, VIDIOC_QBUF, &buf) != 0) {
            ESP_LOGE(TAG, "VIDIOC_QBUF failed");
            return false;
        }
        mmap_buffers_[i].queued_us = queued;
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(video_fd_, VIDIOC_STREAMON, &type) != 0) {
        ESP_LOGE(TAG, "VIDIOC_STREAMON failed");
        return false;
    }
    capture_started_ = true;
    return true;
}

bool EspVideo::StartCaptureForDimensions(uint32_t count, uint32_t width, uint32_t height) {
    const auto preferred = dvp_double_buffer_ ? (width == 320 && height == 240 ? 2u : 1u) : count;
    if (AllocateAndStartCapture(preferred)) {
        if (dvp_double_buffer_)
            ESP_LOGI(TAG, "[CAMERA_BUFFERS] requested=%u actual=%u width=%u height=%u",
                     static_cast<unsigned>(preferred), static_cast<unsigned>(mmap_buffers_.size()),
                     static_cast<unsigned>(width), static_cast<unsigned>(height));
        return true;
    }
    // A failed STREAMON/allocation must be fully released before retrying.
    // Do not change the vendor path for boards which did not opt in.
    if (!dvp_double_buffer_ || preferred != 2 || !ReleaseCaptureBuffers()) return false;
    if (!AllocateAndStartCapture(1)) return false;
    ESP_LOGW(TAG, "[CAMERA_BUFFERS] requested=2 actual=%u fallback=single",
             static_cast<unsigned>(mmap_buffers_.size()));
    return true;
}

// Only called on a stopped stream (or a failed buffer initialization).
bool EspVideo::ReleaseCaptureBuffers() {
    if (capture_started_ || borrowed_) return false; // DMA or a reader still owns a buffer.
    for (auto& b : mmap_buffers_) {
        if (b.start && b.length) munmap(b.start, b.length);
    }
    mmap_buffers_.clear();
    if (!buffers_requested_) return true;
    struct v4l2_requestbuffers req = {};
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(video_fd_, VIDIOC_REQBUFS, &req) != 0) return false;
    buffers_requested_ = false;
    return true;
}

void EspVideo::ShutdownCapture() {
    // Caller owns capture_mutex_ or is constructing the object.
    streaming_on_ = false;
    capture_disabled_ = true;
    recovery_pending_.store(false,std::memory_order_release);
    heap_caps_free(frame_.data);
    frame_ = {};
    sensor_format_ = 0;
    bool closed = true;
    if (video_fd_ >= 0) {
        if (capture_started_) {
            int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            if (ioctl(video_fd_, VIDIOC_STREAMOFF, &type) != 0) {
                // Do not free DMA buffers or destroy a live controller.
                // Quarantine this camera; callers must still release leases.
                ESP_LOGE(TAG, "[CAMERA_FAULT] streamoff failed; resources quarantined errno=%d", errno);
                return;
            }
            capture_started_ = false;
        }
        if (!ReleaseCaptureBuffers()) {
            ESP_LOGW(TAG, "[CAMERA_FAULT] buffer release errno=%d", errno);
        }
        closed = close(video_fd_) == 0;
        if (!closed) ESP_LOGE(TAG, "[CAMERA_FAULT] close failed errno=%d", errno);
        video_fd_ = -1;
    }
    buffers_requested_ = false;
    mmap_buffers_.clear();
    if (video_initialized_) {
        video_initialized_ = false;
        if (closed) {
            const auto rc = esp_video_deinit();
            if (rc != ESP_OK) ESP_LOGE(TAG, "[CAMERA_FAULT] deinit failed rc=%d", static_cast<int>(rc));
        }
    }
}

void EspVideo::NoteCaptureFailure(bool buffer_return) {
    if (!recovery_enabled_) return;
    if (!buffer_return && ++consecutive_capture_errors_ < 2) return;
    if (!recovery_pending_.exchange(true,std::memory_order_acq_rel))
        ESP_LOGW(TAG,"[CAMERA_FAULT] recovery queued cause=%s attempts=%u",
                 buffer_return ? "qbuf" : "dqbuf", recovery_attempts_);
}

bool EspVideo::ReturnCaptureBuffer(struct v4l2_buffer& buf) {
    const auto queued = esp_timer_get_time();
    if (ioctl(video_fd_, VIDIOC_QBUF, &buf) == 0) {
        if (buf.index < mmap_buffers_.size()) mmap_buffers_[buf.index].queued_us = queued;
        return true;
    }
    ESP_LOGE(TAG,"[CAMERA_FAULT] QBUF failed errno=%d",errno);
    NoteCaptureFailure(true);
    return false;
}

int EspVideo::RecoverCapture() {
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (!CaptureRecoveryPending()) return 0;
    if (borrowed_) return -EBUSY;
    if (video_fd_ < 0 || capture_disabled_ || !capture_started_ || mmap_buffers_.empty()) {
        recovery_pending_.store(false,std::memory_order_release);
        return -ENODEV;
    }
    if (encoder_thread_.joinable()) encoder_thread_.join();
    if (recovery_attempts_ >= 2) {
        ESP_LOGE(TAG,"[CAMERA_FAULT] recovery limit reached; disabling capture");
        ShutdownCapture();
        return -ENOTRECOVERABLE;
    }
    ++recovery_attempts_;
    const auto count = static_cast<uint32_t>(mmap_buffers_.size());
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    streaming_on_ = false;
    if (ioctl(video_fd_, VIDIOC_STREAMOFF, &type) != 0) {
        ESP_LOGE(TAG,"[CAMERA_FAULT] recovery streamoff failed errno=%d",errno);
        ShutdownCapture();
        return -ENOTRECOVERABLE;
    }
    capture_started_ = false;
    heap_caps_free(frame_.data);
    frame_.data = nullptr;
    frame_.len = 0;
    frame_.format = 0;
    if (!ReleaseCaptureBuffers() || !StartCaptureForDimensions(count, frame_.width, frame_.height)) {
        ESP_LOGE(TAG,"[CAMERA_FAULT] recovery restart failed");
        ShutdownCapture();
        return -ENOTRECOVERABLE;
    }
    // Retain negotiated dimensions and format, plus all sensor registers.
    streaming_on_ = true;
    consecutive_capture_errors_ = 0;
    recovery_pending_.store(false,std::memory_order_release);
    ESP_LOGI(TAG,"[CAMERA_FAULT] recovery stream restarted attempt=%u; awaiting frame",recovery_attempts_);
    return 0;
}

int EspVideo::ReconfigureCapture(int width, int height, const std::function<int()>& select,
                                 const std::function<int()>& restore_controls) {
#if defined(VIDIOC_G_SENSOR_FMT) && defined(VIDIOC_S_SENSOR_FMT)
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (video_fd_ < 0 || !streaming_on_ || mmap_buffers_.empty()) return -ENODEV;
    if (CaptureRecoveryPending()) return -EAGAIN;
    if (borrowed_) return -EBUSY;
    if (width <= 0 || height <= 0 || !select || !restore_controls) return -EINVAL;
    if (encoder_thread_.joinable()) encoder_thread_.join();

    esp_cam_sensor_format_t original_sensor{};
    struct v4l2_format original = {};
    original.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(video_fd_, VIDIOC_G_SENSOR_FMT, &original_sensor) != 0 ||
        ioctl(video_fd_, VIDIOC_G_FMT, &original) != 0) return -EIO;
    if (original.fmt.pix.width == static_cast<uint32_t>(width) &&
        original.fmt.pix.height == static_cast<uint32_t>(height)) return 0;

    const auto count = static_cast<uint32_t>(mmap_buffers_.size());
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    // From here on failure must never expose mismatched frame metadata.
    const auto disable = [&]() {
        ShutdownCapture();
        ESP_LOGE(TAG, "Camera reconfiguration rollback failed; capture disabled");
        return -ENOTRECOVERABLE;
    };
    if (ioctl(video_fd_, VIDIOC_STREAMOFF, &type) != 0) return disable();
    capture_started_ = false;
    streaming_on_ = false;
    heap_caps_free(frame_.data);
    frame_ = {};
    if (!ReleaseCaptureBuffers()) return disable();

    const auto start = [&](struct v4l2_format desired) -> int {
        const auto expected_width = desired.fmt.pix.width;
        const auto expected_height = desired.fmt.pix.height;
        const auto expected_pixel = desired.fmt.pix.pixelformat;
        if (ioctl(video_fd_, VIDIOC_S_FMT, &desired) != 0) return -EIO;
        struct v4l2_format actual = {};
        actual.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (ioctl(video_fd_, VIDIOC_G_FMT, &actual) != 0 ||
            actual.fmt.pix.width != expected_width || actual.fmt.pix.height != expected_height ||
            actual.fmt.pix.pixelformat != expected_pixel) return -EIO;
        const int rc = restore_controls();
        if (rc) return rc;
        if (!StartCaptureForDimensions(count, actual.fmt.pix.width, actual.fmt.pix.height)) return -EIO;
        sensor_format_ = actual.fmt.pix.pixelformat;
        UpdateFrameDimensions(actual.fmt.pix.width, actual.fmt.pix.height);
        streaming_on_ = true;
        return 0;
    };
    int rc = select();
    if (!rc) {
        struct v4l2_format desired = original;
        desired.fmt.pix.width = width;
        desired.fmt.pix.height = height;
        desired.fmt.pix.bytesperline = 0;
        desired.fmt.pix.sizeimage = 0;
        rc = start(desired);
    }
    if (!rc) return 0;

    // Failed mode programming may have written some sensor registers. Restore
    // the entire native format and capture configuration, not just dimensions.
    // AllocateAndStartCapture returns false only before a successful STREAMON.
    if (!ReleaseCaptureBuffers() ||
        ioctl(video_fd_, VIDIOC_S_SENSOR_FMT, &original_sensor) != 0 ||
        start(original) != 0) return disable();
    ESP_LOGW(TAG, "Camera mode change failed (%d); original stream restored", rc);
    return rc;
#else
    (void)width; (void)height; (void)select; (void)restore_controls;
    return -ENOTSUP;
#endif
}

EspVideo::~EspVideo() {
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (encoder_thread_.joinable())
        encoder_thread_.join();
    ShutdownCapture();
}

void EspVideo::SetExplainUrl(const std::string& url, const std::string& token) {
    explain_url_ = url;
    explain_token_ = token;
}

void EspVideo::ConfirmCapture() {
    if (recovery_enabled_) {
        consecutive_capture_errors_ = 0;
        if (recovery_attempts_) {
            ESP_LOGI(TAG,"[CAMERA_FAULT] recovery confirmed by frame attempt=%u",recovery_attempts_);
            recovery_attempts_ = 0;
        }
    }
}

EspVideo::BorrowedFrame::~BorrowedFrame() { Reset(); }

EspVideo::BorrowedFrame::BorrowedFrame(BorrowedFrame&& other) noexcept {
    *this = std::move(other);
}

EspVideo::BorrowedFrame& EspVideo::BorrowedFrame::operator=(BorrowedFrame&& other) noexcept {
    if (this == &other) return *this;
    Reset();
    owner_ = other.owner_; index_ = other.index_; format_ = other.format_;
    pixels_ = other.pixels_; size_ = other.size_;
    other.owner_ = nullptr; other.pixels_ = nullptr; other.size_ = 0;
    return *this;
}

bool EspVideo::BorrowedFrame::Reset() {
    auto* owner = owner_;
    owner_ = nullptr; pixels_ = nullptr; size_ = 0;
    return !owner || owner->ReturnBorrowedCapture(index_);
}

bool EspVideo::ReturnBorrowedCapture(uint32_t index) {
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (!borrowed_ || index != borrowed_index_ || index >= mmap_buffers_.size()) return false;
    struct v4l2_buffer buf = {};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    const bool returned = ReturnCaptureBuffer(buf);
    // Even a failed QBUF ends CPU ownership; recovery must rebuild the stream.
    borrowed_ = false;
    return returned;
}

bool EspVideo::CanBorrowCapture() const {
#if defined(CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE) || defined(CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP)
    return false;
#else
    if (!dvp_double_buffer_ || borrowed_ || !streaming_on_ || CaptureRecoveryPending() ||
        frame_.width != 320 || frame_.height != 240 || mmap_buffers_.size() != 2 ||
        (sensor_format_ != V4L2_PIX_FMT_YUYV && sensor_format_ != V4L2_PIX_FMT_UYVY &&
         sensor_format_ != V4L2_PIX_FMT_YUV422P)) return false;
    constexpr size_t bytes = 320u * 240u * 2u;
    for (const auto& b : mmap_buffers_)
        if (!b.start || b.length < bytes || reinterpret_cast<uintptr_t>(b.start) % 16 != 0) return false;
    return true;
#endif
}

bool EspVideo::BorrowCaptureFrame(int discard_frames, int64_t max_queue_age_us,
                                 BorrowedFrame& out, CaptureWindow& window) {
    window = {};
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (out.Pixels() || !CanBorrowCapture() || discard_frames < 0 ||
        discard_frames > 3 || max_queue_age_us <= 0) return false;
    if (encoder_thread_.joinable()) encoder_thread_.join();
    // A two-buffer queue may contain two old images, even when the previous
    // capture was recent. Check the actual QBUF bound, never assume FIFO age.
    for (int i = 0; i <= discard_frames + 2; ++i) {
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        const auto start = esp_timer_get_time();
        if (ioctl(video_fd_, VIDIOC_DQBUF, &buf) != 0) {
            ESP_LOGE(TAG, "[CAMERA_FAULT] loan DQBUF failed errno=%d", errno);
            NoteCaptureFailure(false);
            return false;
        }
        const auto now = esp_timer_get_time();
        window.wait_us += static_cast<unsigned long>(now - start);
        if (buf.index >= mmap_buffers_.size() || !mmap_buffers_[buf.index].start ||
            buf.bytesused != 320u * 240u * 2u || buf.bytesused > mmap_buffers_[buf.index].length) {
            (void)ReturnCaptureBuffer(buf);
            NoteCaptureFailure(false);
            return false;
        }
        const auto& b = mmap_buffers_[buf.index];
        const auto queued = b.queued_us;
        if (i < discard_frames || queued < 0 || now < queued || now - queued > max_queue_age_us) {
            if (!ReturnCaptureBuffer(buf)) return false;
            ++window.extra_discarded;
            continue;
        }
        window.queued_us = queued;
        window.dequeued_us = now;
        // requeued_us remains unknown until the loan is returned.
        borrowed_ = true; borrowed_index_ = buf.index;
        out.owner_ = this; out.index_ = buf.index;
        out.pixels_ = static_cast<const uint8_t*>(b.start);
        out.size_ = buf.bytesused;
        out.format_ = sensor_format_ == V4L2_PIX_FMT_YUV422P ? V4L2_PIX_FMT_YUYV : sensor_format_;
        window.buffer_us = static_cast<unsigned long>(esp_timer_get_time() - now);
        ConfirmCapture();
        return true;
    }
    return false;
}

bool EspVideo::Capture() { return CaptureFrame(true, 2); }

bool EspVideo::CaptureFrame(bool preview, int discard_frames, bool reuse_aligned_frame,
                            CaptureWindow* window) {
    if (window) *window = {};
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (encoder_thread_.joinable()) {
        encoder_thread_.join();
    }

    if (!streaming_on_ || video_fd_ < 0) {
        ESP_LOGE(TAG, "Capture failed: camera did not initialize (streaming_on_=%d, video_fd_=%d)",
                 streaming_on_, video_fd_);
        return false;
    }

    if (CaptureRecoveryPending()) return false;
    for (int i = 0; i <= discard_frames; i++) {
        struct v4l2_buffer buf = {};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        const int64_t wait_started = window ? esp_timer_get_time() : 0;
        if (ioctl(video_fd_, VIDIOC_DQBUF, &buf) != 0) {
            ESP_LOGE(TAG, "[CAMERA_FAULT] DQBUF failed errno=%d", errno);
            NoteCaptureFailure(false);
            return false;
        }
        if (buf.index >= mmap_buffers_.size() || !mmap_buffers_[buf.index].start ||
            buf.bytesused > mmap_buffers_[buf.index].length || !buf.bytesused) {
            ESP_LOGE(TAG,"[CAMERA_FAULT] invalid frame index=%lu bytes=%lu",
                     static_cast<unsigned long>(buf.index),static_cast<unsigned long>(buf.bytesused));
            (void)ReturnCaptureBuffer(buf);
            NoteCaptureFailure(false);
            return false;
        }
        if (window) window->wait_us += static_cast<unsigned long>(esp_timer_get_time()-wait_started);
        if (i == discard_frames) {
            if (window) {
                window->dequeued_us = esp_timer_get_time();
                if (mmap_buffers_.size() > 1)
                    window->queued_us = mmap_buffers_[buf.index].queued_us;
            }
            // Save a frame copy in PSRAM. The streaming owner can lend
            // the exact-sized JPEG-aligned allocation from its previous frame.
            // Non-streaming boards retain their existing allocation path.
            const bool reusable = reuse_aligned_frame && frame_.data &&
                frame_.len == buf.bytesused &&
                reinterpret_cast<uintptr_t>(frame_.data) % 16 == 0;
            if (!reusable) {
                heap_caps_free(frame_.data);
                frame_.data = nullptr;
            }
            frame_.format = 0;
            frame_.len = buf.bytesused;
            if (!frame_.data) {
                constexpr uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
                frame_.data = static_cast<uint8_t*>(reuse_aligned_frame
                    ? heap_caps_aligned_alloc(16, frame_.len, caps)
                    : heap_caps_malloc(frame_.len, caps));
            }
            if (!frame_.data) {
                ESP_LOGE(TAG, "alloc frame copy failed: need allocate %lu bytes", buf.bytesused);
                (void)ReturnCaptureBuffer(buf);
                return false;
            }

            // Routine streaming frames do not need a warning/hexdump.
            // Preserve the existing diagnostic for ordinary capture callers.
            if (!reuse_aligned_frame) {
#ifdef CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
                ESP_LOGW(TAG,
                         "mmap_buffers_[buf.index].length = %d, sensor_width = %d, sensor_height = %d",
                         mmap_buffers_[buf.index].length, sensor_width_, sensor_height_);
#else
                ESP_LOGW(TAG,
                         "mmap_buffers_[buf.index].length = %d, frame.width = %d, frame.height = %d",
                         mmap_buffers_[buf.index].length, frame_.width, frame_.height);
#endif
                ESP_LOG_BUFFER_HEXDUMP(TAG, mmap_buffers_[buf.index].start,
                                       MIN(mmap_buffers_[buf.index].length, 256), ESP_LOG_DEBUG);
            }

            switch (sensor_format_) {
                case V4L2_PIX_FMT_RGB565:
                case V4L2_PIX_FMT_RGB24:
                case V4L2_PIX_FMT_YUYV:
                case V4L2_PIX_FMT_UYVY:
                case V4L2_PIX_FMT_YUV420:
                case V4L2_PIX_FMT_GREY:
#ifdef CONFIG_XIAOZHI_CAMERA_ALLOW_JPEG_INPUT
                case V4L2_PIX_FMT_JPEG:
#endif  // CONFIG_XIAOZHI_CAMERA_ALLOW_JPEG_INPUT
#ifdef CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP
                {
                    auto src16 = (uint16_t*)mmap_buffers_[buf.index].start;
                    auto dst16 = (uint16_t*)frame_.data;
                    size_t count = (size_t)mmap_buffers_[buf.index].length / 2;
                    for (size_t i = 0; i < count; i++) {
                        dst16[i] = __builtin_bswap16(src16[i]);
                    }
                }
#else
                    memcpy(frame_.data, mmap_buffers_[buf.index].start,
                           MIN(mmap_buffers_[buf.index].length, frame_.len));
#endif  // CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP
                    frame_.format = sensor_format_;
                    break;
                case V4L2_PIX_FMT_YUV422P: {
                    // 这个格式是 422 YUYV，不是 planer
                    frame_.format = V4L2_PIX_FMT_YUYV;
#ifdef CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP
                    {
                        auto src16 = (uint16_t*)mmap_buffers_[buf.index].start;
                        auto dst16 = (uint16_t*)frame_.data;
                        size_t count = (size_t)mmap_buffers_[buf.index].length / 2;
                        for (size_t i = 0; i < count; i++) {
                            dst16[i] = __builtin_bswap16(src16[i]);
                        }
                    }
#else
                    memcpy(frame_.data, mmap_buffers_[buf.index].start,
                           MIN(mmap_buffers_[buf.index].length, frame_.len));
#endif  // CONFIG_XIAOZHI_ENABLE_CAMERA_ENDIANNESS_SWAP
                    break;
                }
                case V4L2_PIX_FMT_RGB565X: {
                    // 大端序的 RGB565 需要转换为小端序
                    // 目前 esp_video 的大小端都会返回格式为 RGB565，不会返回格式为 RGB565X，此 case
                    // 用于未来版本兼容
                    auto src16 = (uint16_t*)mmap_buffers_[buf.index].start;
                    auto dst16 = (uint16_t*)frame_.data;
                    size_t pixel_count = (size_t)frame_.width * (size_t)frame_.height;
                    for (size_t i = 0; i < pixel_count; i++) {
                        dst16[i] = __builtin_bswap16(src16[i]);
                    }
                    frame_.format = V4L2_PIX_FMT_RGB565;
                    break;
                }
                default:
                    ESP_LOGE(TAG, "unsupported sensor format: 0x%08lx", sensor_format_);
                    (void)ReturnCaptureBuffer(buf);
                    return false;
            }

#ifdef CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
#ifndef CONFIG_SOC_PPA_SUPPORTED
            uint8_t* rotate_dst = (uint8_t*)heap_caps_aligned_alloc(
                64, frame_.len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (rotate_dst == nullptr) {
                ESP_LOGE(TAG, "Failed to allocate memory for rotate image");
                (void)ReturnCaptureBuffer(buf);
                return false;
            }
            uint8_t* rotate_src = (uint8_t*)frame_.data;

            esp_imgfx_rotate_cfg_t rotate_cfg = {
                .in_res =
                    {
                        .width = static_cast<int16_t>(sensor_width_),
                        .height = static_cast<int16_t>(sensor_height_),
                    },
                .degree = IMAGE_ROTATION_ANGLE,
            };
            switch (frame_.format) {
                case V4L2_PIX_FMT_RGB565:
                    rotate_cfg.in_pixel_fmt = ESP_IMGFX_PIXEL_FMT_RGB565_LE;
                    break;
                case V4L2_PIX_FMT_YUYV:
                case V4L2_PIX_FMT_UYVY:
                    // Rotate packed YUV422 as opaque 16-bit pixels. The rotation
                    // operation only needs the pixel size and does not convert color.
                    rotate_cfg.in_pixel_fmt = ESP_IMGFX_PIXEL_FMT_RGB565_LE;
                    break;
                case V4L2_PIX_FMT_GREY:
                    rotate_cfg.in_pixel_fmt = ESP_IMGFX_PIXEL_FMT_Y;
                    break;
                case V4L2_PIX_FMT_RGB24:
                    rotate_cfg.in_pixel_fmt = ESP_IMGFX_PIXEL_FMT_RGB888;
                    break;
                default:
                    ESP_LOGE(TAG, "unsupported sensor format: 0x%08lx", sensor_format_);
                    (void)ReturnCaptureBuffer(buf);
                    return false;
            }
            esp_imgfx_rotate_handle_t rotate_handle = nullptr;
            esp_imgfx_err_t imgfx_err = esp_imgfx_rotate_open(&rotate_cfg, &rotate_handle);
            if (imgfx_err != ESP_IMGFX_ERR_OK || rotate_handle == nullptr) {
                ESP_LOGE(TAG, "esp_imgfx_rotate_create failed");
                (void)ReturnCaptureBuffer(buf);
                return false;
            }

            esp_imgfx_data_t rotate_input_data = {
                .data = rotate_src,
                .data_len = frame_.len,
            };
            esp_imgfx_data_t rotate_output_data = {
                .data = rotate_dst,
                .data_len = frame_.len,
            };

            imgfx_err =
                esp_imgfx_rotate_process(rotate_handle, &rotate_input_data, &rotate_output_data);
            if (imgfx_err != ESP_IMGFX_ERR_OK) {
                ESP_LOGE(TAG, "esp_imgfx_rotate_process failed");
                heap_caps_free(rotate_dst);
                rotate_dst = nullptr;
                (void)ReturnCaptureBuffer(buf);
                esp_imgfx_rotate_close(rotate_handle);
                rotate_handle = nullptr;
                return false;
            }

            frame_.data = rotate_dst;

            heap_caps_free(rotate_src);
            rotate_src = nullptr;

            esp_imgfx_rotate_close(rotate_handle);
            rotate_handle = nullptr;
#else   // CONFIG_SOC_PPA_SUPPORTED
            uint8_t* rotate_src = nullptr;

            ppa_srm_color_mode_t ppa_color_mode;
            switch (frame_.format) {
                case V4L2_PIX_FMT_RGB565:
                    rotate_src = (uint8_t*)frame_.data;
                    ppa_color_mode = PPA_SRM_COLOR_MODE_RGB565;
                    break;
                case V4L2_PIX_FMT_RGB24:
                    rotate_src = (uint8_t*)frame_.data;
                    ppa_color_mode = PPA_SRM_COLOR_MODE_RGB888;
                    break;
                case V4L2_PIX_FMT_YUYV:
                case V4L2_PIX_FMT_UYVY: {
                    ESP_LOGW(TAG,
                             "YUV422 format is not supported for PPA rotation, using software "
                             "conversion to RGB888");
                    rotate_src = (uint8_t*)heap_caps_malloc(frame_.width * frame_.height * 3,
                                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                    if (rotate_src == nullptr) {
                        ESP_LOGE(TAG, "Failed to allocate memory for rotate image");
                        (void)ReturnCaptureBuffer(buf);
                        return false;
                    }
                    esp_imgfx_color_convert_cfg_t convert_cfg = {
                        .in_res = {.width = static_cast<int16_t>(frame_.width),
                                   .height = static_cast<int16_t>(frame_.height)},
                        .in_pixel_fmt = static_cast<esp_imgfx_pixel_fmt_t>(frame_.format),
                        .out_pixel_fmt = ESP_IMGFX_PIXEL_FMT_RGB888,
                    };
                    esp_imgfx_color_convert_handle_t convert_handle = nullptr;
                    esp_imgfx_err_t err =
                        esp_imgfx_color_convert_open(&convert_cfg, &convert_handle);
                    if (err != ESP_IMGFX_ERR_OK || convert_handle == nullptr) {
                        ESP_LOGE(TAG, "esp_imgfx_color_convert_open failed");
                        heap_caps_free(rotate_src);
                        rotate_src = nullptr;
                        (void)ReturnCaptureBuffer(buf);
                        return false;
                    }
                    esp_imgfx_data_t convert_input_data = {
                        .data = frame_.data,
                        .data_len = frame_.len,
                    };
                    esp_imgfx_data_t convert_output_data = {
                        .data = rotate_src,
                        .data_len = static_cast<uint32_t>(frame_.width * frame_.height * 3),
                    };
                    err = esp_imgfx_color_convert_process(convert_handle, &convert_input_data,
                                                          &convert_output_data);
                    if (err != ESP_IMGFX_ERR_OK) {
                        ESP_LOGE(TAG, "esp_imgfx_color_convert_process failed");
                        heap_caps_free(rotate_src);
                        rotate_src = nullptr;
                        esp_imgfx_color_convert_close(convert_handle);
                        convert_handle = nullptr;
                        (void)ReturnCaptureBuffer(buf);
                        return false;
                    }
                    esp_imgfx_color_convert_close(convert_handle);
                    convert_handle = nullptr;
                    ppa_color_mode = PPA_SRM_COLOR_MODE_RGB888;
                    heap_caps_free(frame_.data);
                    frame_.data = rotate_src;
                    frame_.len = frame_.width * frame_.height * 3;
                    break;
                }
                default:
                    ESP_LOGE(TAG, "unsupported sensor format for PPA rotation: 0x%08lx",
                             sensor_format_);
                    (void)ReturnCaptureBuffer(buf);
                    return false;
            }

            uint8_t* rotate_dst = (uint8_t*)heap_caps_malloc(
                frame_.width * frame_.height * 2,
                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT | MALLOC_CAP_CACHE_ALIGNED);
            if (rotate_dst == nullptr) {
                ESP_LOGE(TAG, "Failed to allocate memory for rotate image");
                (void)ReturnCaptureBuffer(buf);
                return false;
            }

            ppa_client_handle_t ppa_client = nullptr;
            ppa_client_config_t client_cfg = {
                .oper_type = PPA_OPERATION_SRM,
                .max_pending_trans_num = 1,
            };
            esp_err_t err = ppa_register_client(&client_cfg, &ppa_client);
            if (err != ESP_OK || ppa_client == nullptr) {
                ESP_LOGE(TAG, "ppa_register_client failed: %d", (int)err);
                heap_caps_free(rotate_dst);
                rotate_dst = nullptr;
                (void)ReturnCaptureBuffer(buf);
                return false;
            }

            ppa_srm_rotation_angle_t ppa_angle = IMAGE_ROTATION_ANGLE;

            ppa_srm_oper_config_t srm_cfg = {};
            srm_cfg.in.buffer = (void*)rotate_src;
            srm_cfg.in.pic_w = sensor_width_;
            srm_cfg.in.pic_h = sensor_height_;
            srm_cfg.in.block_w = sensor_width_;
            srm_cfg.in.block_h = sensor_height_;
            srm_cfg.in.block_offset_x = 0;
            srm_cfg.in.block_offset_y = 0;
            srm_cfg.in.srm_cm = ppa_color_mode;

            srm_cfg.out.buffer = (void*)rotate_dst;
            srm_cfg.out.buffer_size = frame_.len;
            srm_cfg.out.pic_w = frame_.width;
            srm_cfg.out.pic_h = frame_.height;
            srm_cfg.out.block_offset_x = 0;
            srm_cfg.out.block_offset_y = 0;
            srm_cfg.out.srm_cm = PPA_SRM_COLOR_MODE_RGB565;

            // 等比例缩放 1.0
            srm_cfg.scale_x = 1.0f;
            srm_cfg.scale_y = 1.0f;
            srm_cfg.rotation_angle = ppa_angle;
            srm_cfg.mode = PPA_TRANS_MODE_BLOCKING;
            srm_cfg.user_data = nullptr;

            err = ppa_do_scale_rotate_mirror(ppa_client, &srm_cfg);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "ppa_do_scale_rotate_mirror failed: %d", (int)err);
                heap_caps_free(rotate_dst);
                rotate_dst = nullptr;
                (void)ppa_unregister_client(ppa_client);
                (void)ReturnCaptureBuffer(buf);
                return false;
            }

            (void)ppa_unregister_client(ppa_client);

            frame_.data = rotate_dst;
            frame_.len = frame_.width * frame_.height * 2;
            frame_.format = V4L2_PIX_FMT_RGB565;
            heap_caps_free(rotate_src);
            rotate_src = nullptr;
#endif  // CONFIG_SOC_PPA_SUPPORTED
#endif  // CONFIG_XIAOZHI_ENABLE_ROTATE_CAMERA_IMAGE
        }

        const int64_t queue_us = window ? esp_timer_get_time() : -1;
        if (window && i == discard_frames && window->dequeued_us >= 0)
            window->buffer_us = static_cast<unsigned long>(queue_us-window->dequeued_us);
        if (!ReturnCaptureBuffer(buf)) {
            if (window) *window = {};
            if (recovery_enabled_) return false;
        } else if (window) {
            if (i < discard_frames) window->queued_us = queue_us;
            else window->requeued_us = queue_us;
        }
    }
    ConfirmCapture();

    if (!preview)
        return true;

    // 显示预览图片
    auto display = Board::GetInstance().GetDisplay();
    if (display != nullptr) {
        if (!frame_.data) {
            ESP_LOGE(TAG, "frame.data is null");
            return false;
        }
        uint16_t w = frame_.width;
        uint16_t h = frame_.height;
        size_t lvgl_image_size = frame_.len;
        size_t stride = ((w * 2) + 3) & ~3;  // 4字节对齐
        lv_color_format_t color_format = LV_COLOR_FORMAT_RGB565;
        uint8_t* data = nullptr;

        switch (frame_.format) {
            // LVGL 显示 YUV 系的图像似乎都有问题，暂时转换为 RGB565 显示
            case V4L2_PIX_FMT_YUYV:
            case V4L2_PIX_FMT_UYVY:
            case V4L2_PIX_FMT_YUV420:
            case V4L2_PIX_FMT_RGB24: {
                color_format = LV_COLOR_FORMAT_RGB565;
                data = (uint8_t*)heap_caps_malloc(w * h * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (data == nullptr) {
                    ESP_LOGE(TAG, "Failed to allocate memory for preview image");
                    return false;
                }
                esp_imgfx_color_convert_cfg_t convert_cfg = {
                    .in_res = {.width = static_cast<int16_t>(frame_.width),
                               .height = static_cast<int16_t>(frame_.height)},
                    .in_pixel_fmt = static_cast<esp_imgfx_pixel_fmt_t>(frame_.format),
                    .out_pixel_fmt = ESP_IMGFX_PIXEL_FMT_RGB565_LE,
                    .color_space_std = ESP_IMGFX_COLOR_SPACE_STD_BT601,
                };
                esp_imgfx_color_convert_handle_t convert_handle = nullptr;
                esp_imgfx_err_t err = esp_imgfx_color_convert_open(&convert_cfg, &convert_handle);
                if (err != ESP_IMGFX_ERR_OK || convert_handle == nullptr) {
                    ESP_LOGE(TAG, "esp_imgfx_color_convert_open failed");
                    heap_caps_free(data);
                    data = nullptr;
                    return false;
                }
                esp_imgfx_data_t convert_input_data = {
                    .data = frame_.data,
                    .data_len = frame_.len,
                };
                esp_imgfx_data_t convert_output_data = {
                    .data = data,
                    .data_len = static_cast<uint32_t>(w * h * 2),
                };
                err = esp_imgfx_color_convert_process(convert_handle, &convert_input_data,
                                                      &convert_output_data);
                if (err != ESP_IMGFX_ERR_OK) {
                    ESP_LOGE(TAG, "esp_imgfx_color_convert_process failed");
                    heap_caps_free(data);
                    data = nullptr;
                    esp_imgfx_color_convert_close(convert_handle);
                    convert_handle = nullptr;
                    return false;
                }
                esp_imgfx_color_convert_close(convert_handle);
                convert_handle = nullptr;
                lvgl_image_size = w * h * 2;
                break;
            }

            case V4L2_PIX_FMT_RGB565:
                data = (uint8_t*)heap_caps_malloc(w * h * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (data == nullptr) {
                    ESP_LOGE(TAG, "Failed to allocate memory for preview image");
                    return false;
                }
                memcpy(data, frame_.data, frame_.len);
                lvgl_image_size = frame_.len;  // fallthrough 时兼顾 YUYV 与 RGB565
                break;

#ifdef CONFIG_XIAOZHI_CAMERA_ALLOW_JPEG_INPUT
            case V4L2_PIX_FMT_JPEG: {
                uint8_t* out_data = nullptr;  // out data is allocated by jpeg_to_image
                size_t out_len = 0;
                size_t out_width = 0;
                size_t out_height = 0;
                size_t out_stride = 0;

                // Decode only as large as the screen: a full-size HD frame needs a ~1.8 MB
                // buffer, which fails while the previous preview is still held. The AI
                // still receives the original frame_ in Explain().
                esp_err_t ret = jpeg_to_image_fit(frame_.data, frame_.len,
                                                  static_cast<size_t>(display->width()),
                                                  static_cast<size_t>(display->height()), &out_data,
                                                  &out_len, &out_width, &out_height, &out_stride);
                if (ret != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to decode JPEG image: %d (%s)", (int)ret,
                             esp_err_to_name(ret));
                    if (out_data) {
                        heap_caps_free(out_data);
                        out_data = nullptr;
                    }
                    return false;
                }

                data = out_data;
                w = out_width;
                h = out_height;
                lvgl_image_size = out_len;
                stride = out_stride;
                break;
            }
#endif
            default:
                ESP_LOGE(TAG, "unsupported frame format: 0x%08lx", frame_.format);
                return false;
        }

        auto image =
            std::make_unique<LvglAllocatedImage>(data, lvgl_image_size, w, h, stride, color_format);
        display->SetPreviewImage(std::move(image));
    }
    return true;
}

bool EspVideo::SetHMirror(bool enabled) {
    if (VideoFd() < 0)
        return false;
    struct v4l2_ext_controls ctrls = {};
    struct v4l2_ext_control ctrl = {};
    ctrl.id = V4L2_CID_HFLIP;
    ctrl.value = enabled ? 1 : 0;
    ctrls.ctrl_class = V4L2_CTRL_CLASS_USER;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    if (ioctl(video_fd_, VIDIOC_S_EXT_CTRLS, &ctrls) != 0) {
        ESP_LOGE(TAG, "set HFLIP failed");
        return false;
    }
    return true;
}

bool EspVideo::SetVFlip(bool enabled) {
    if (VideoFd() < 0)
        return false;
    struct v4l2_ext_controls ctrls = {};
    struct v4l2_ext_control ctrl = {};
    ctrl.id = V4L2_CID_VFLIP;
    ctrl.value = enabled ? 1 : 0;
    ctrls.ctrl_class = V4L2_CTRL_CLASS_USER;
    ctrls.count = 1;
    ctrls.controls = &ctrl;
    if (ioctl(video_fd_, VIDIOC_S_EXT_CTRLS, &ctrls) != 0) {
        ESP_LOGE(TAG, "set VFLIP failed");
        return false;
    }
    return true;
}

/**
 * @brief 将摄像头捕获的图像发送到远程服务器进行AI分析和解释
 *
 * 该函数将当前摄像头缓冲区中的图像编码为JPEG格式，并通过HTTP POST请求
 * 以multipart/form-data的形式发送到指定的解释服务器。服务器将根据提供的
 * 问题对图像进行AI分析并返回结果。
 *
 * 实现特点：
 * - 使用独立线程编码JPEG，与主线程分离
 * - 采用分块传输编码(chunked transfer encoding)优化内存使用
 * - 通过队列机制实现编码线程和发送线程的数据同步
 * - 支持设备ID、客户端ID和认证令牌的HTTP头部配置
 *
 * @param question 要向AI提出的关于图像的问题，将作为表单字段发送
 * @return 成功时返回服务器的 JSON 响应，失败时返回可读错误信息
 *
 * @note 调用此函数前必须先调用SetExplainUrl()设置服务器URL
 * @note 函数会等待之前的编码线程完成后再开始新的处理
 * @warning 如果摄像头缓冲区为空或网络连接失败，将返回错误信息
 */
std::expected<std::string, std::string> EspVideo::Explain(const std::string& question) {
    std::lock_guard<std::recursive_mutex> lock(capture_mutex_);
    if (!frame_.data || frame_.len == 0)
        return std::unexpected("No camera frame captured");
    if (explain_url_.empty()) {
        return std::unexpected("Image explain URL or token is not set");
    }

    // 创建局部的 JPEG 队列, 40 entries is about to store 512 * 40 = 20480 bytes of JPEG data
    QueueHandle_t jpeg_queue = xQueueCreate(40, sizeof(JpegChunk));
    if (jpeg_queue == nullptr) {
        ESP_LOGE(TAG, "Failed to create JPEG queue");
        return std::unexpected("Failed to create JPEG queue");
    }

    auto log_memory = [](const char* stage) {
        constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
        ESP_LOGI(
            TAG,
            "Photo memory: stage=%s, internal_free=%u, internal_min=%u, internal_largest=%u, "
            "psram_free=%u",
            stage, static_cast<unsigned>(heap_caps_get_free_size(internal)),
            static_cast<unsigned>(heap_caps_get_minimum_free_size(internal)),
            static_cast<unsigned>(heap_caps_get_largest_free_block(internal)),
            static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)));
    };
    // Declared before the encoder and HTTP locals so every exit reports after
    // their cleanup. The minimum is since boot, not a per-request minimum.
    struct MemoryReport {
        decltype(log_memory)& report;
        ~MemoryReport() { report("request_done"); }
    } memory_report{log_memory};
    log_memory("encode_start");
    bool encoded = false;
    try {
        encoder_thread_ = std::thread([this, jpeg_queue, &encoded]() {
            uint16_t w = frame_.width ? frame_.width : 320;
            uint16_t h = frame_.height ? frame_.height : 240;
            v4l2_pix_fmt_t enc_fmt = frame_.format;
            encoded = image_to_jpeg_cb(
                frame_.data, frame_.len, w, h, enc_fmt, 80,
                [](void* arg, size_t index, const void* data, size_t len) -> size_t {
                    auto jpeg_queue = static_cast<QueueHandle_t>(arg);
                    JpegChunk chunk = {.data = nullptr, .len = len};
                    if (index == 0 && data != nullptr && len > 0) {
                        chunk.data = (uint8_t*)heap_caps_aligned_alloc(
                            16, len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                        if (chunk.data == nullptr) {
                            ESP_LOGE(TAG, "Failed to allocate %zu bytes for JPEG chunk", len);
                            chunk.len = 0;
                        } else {
                            memcpy(chunk.data, data, len);
                        }
                    } else {
                        chunk.len = 0;  // Sentinel or error
                    }
                    xQueueSend(jpeg_queue, &chunk, portMAX_DELAY);
                    return len;
                },
                jpeg_queue);

            if (!encoded) {
                JpegChunk chunk = {.data = nullptr, .len = 0};
                xQueueSend(jpeg_queue, &chunk, portMAX_DELAY);
            }
        });
    } catch (const std::exception&) {
        vQueueDelete(jpeg_queue);
        log_memory("encoder_task_failed");
        return std::unexpected("Not enough memory to start the JPEG encoder");
    }

    // The pinned encoder emits one complete JPEG and an end marker. Its queue
    // cannot fill before join. Reclaim codec scratch space and the task stack
    // before TCP allocates its receive task from internal RAM.
    encoder_thread_.join();
    log_memory("encode_done");

    auto drain_jpeg_queue = [jpeg_queue]() {
        JpegChunk chunk;
        while (xQueueReceive(jpeg_queue, &chunk, portMAX_DELAY) == pdPASS) {
            if (chunk.data != nullptr) {
                heap_caps_free(chunk.data);
            } else {
                break;
            }
        }
        vQueueDelete(jpeg_queue);
    };

    JpegChunk first_chunk;
    if (!encoded || xQueuePeek(jpeg_queue, &first_chunk, 0) != pdPASS ||
        first_chunk.data == nullptr || first_chunk.len == 0) {
        drain_jpeg_queue();
        return std::unexpected("Failed to encode image to JPEG");
    }
    log_memory("http_open");

    auto network = Board::GetInstance().GetNetwork();
    auto http = network->CreateHttp(3);
    if (!http) {
        drain_jpeg_queue();
        return std::unexpected("Could not create the image HTTP client");
    }
    // The local vision gateway waits for Gemini image analysis before replying.
    // This tool runs in a dedicated MCP worker, not the UI/audio event loop.
    http->SetTimeout(45000);
    // 构造multipart/form-data请求体
    std::string boundary = "----ESP32_CAMERA_BOUNDARY";

    // 配置HTTP客户端，使用分块传输编码
    http->SetHeader("Device-Id", SystemInfo::GetMacAddress().c_str());
    http->SetHeader("Client-Id", Board::GetInstance().GetUuid().c_str());
    if (!explain_token_.empty()) {
        http->SetHeader("Authorization", "Bearer " + explain_token_);
    }
    http->SetHeader("Content-Type", "multipart/form-data; boundary=" + boundary);
    http->SetHeader("Transfer-Encoding", "chunked");
    if (auto opened = http->Open("POST", explain_url_); !opened) {
        ESP_LOGE(TAG, "Failed to connect to explain URL: %s", opened.error().ToString().c_str());
        log_memory("http_open_failed");
        drain_jpeg_queue();
        return std::unexpected("Failed to connect to explain URL");
    }
    log_memory("http_connected");

    auto write_or_fail = [&http](const char* data, size_t size) -> bool {
        if (auto written = http->Write(data, size); !written || (size > 0 && *written <= 0)) {
            ESP_LOGE(TAG, "Failed to upload photo");
            return true;
        }
        return false;
    };

    {
        // 第一块：question字段
        std::string question_field;
        question_field += "--" + boundary + "\r\n";
        question_field += "Content-Disposition: form-data; name=\"question\"\r\n";
        question_field += "\r\n";
        question_field += question + "\r\n";
        if (write_or_fail(question_field.c_str(), question_field.size())) {
            drain_jpeg_queue();
            http->Close();
            return std::unexpected("Failed to upload photo");
        }
    }
    {
        // 第二块：文件字段头部
        std::string file_header;
        file_header += "--" + boundary + "\r\n";
        file_header += "Content-Disposition: form-data; name=\"file\"; filename=\"camera.jpg\"\r\n";
        file_header += "Content-Type: image/jpeg\r\n";
        file_header += "\r\n";
        if (write_or_fail(file_header.c_str(), file_header.size())) {
            drain_jpeg_queue();
            http->Close();
            return std::unexpected("Failed to upload photo");
        }
    }

    // 第三块：JPEG数据
    size_t total_sent = 0;
    bool saw_terminator = false;
    while (true) {
        JpegChunk chunk;
        if (xQueueReceive(jpeg_queue, &chunk, portMAX_DELAY) != pdPASS) {
            ESP_LOGE(TAG, "Failed to receive JPEG chunk");
            break;
        }
        if (chunk.data == nullptr) {
            saw_terminator = true;
            break;  // The last chunk
        }
        const bool write_failed = write_or_fail((const char*)chunk.data, chunk.len);
        heap_caps_free(chunk.data);
        if (write_failed) {
            drain_jpeg_queue();
            http->Close();
            return std::unexpected("Failed to upload photo");
        }
        total_sent += chunk.len;
    }
    // 清理队列
    vQueueDelete(jpeg_queue);

    if (!saw_terminator || total_sent == 0) {
        ESP_LOGE(TAG, "JPEG encoder failed or produced empty output");
        return std::unexpected("Failed to encode image to JPEG");
    }

    {
        // 第四块：multipart尾部
        std::string multipart_footer;
        multipart_footer += "\r\n--" + boundary + "--\r\n";
        if (write_or_fail(multipart_footer.c_str(), multipart_footer.size())) {
            http->Close();
            return std::unexpected("Failed to upload photo");
        }
    }
    // 结束块
    if (write_or_fail("", 0)) {
        http->Close();
        return std::unexpected("Failed to upload photo");
    }

    auto status_code = http->GetStatusCode();
    if (!status_code) {
        ESP_LOGE(TAG, "Failed to read HTTP status: %s", status_code.error().ToString().c_str());
        http->Close();
        return std::unexpected("Failed to upload photo");
    }
    if (*status_code != 200) {
        ESP_LOGE(TAG, "Failed to upload photo, status code: %d", *status_code);
        http->Close();
        return std::unexpected("Failed to upload photo");
    }

    std::string result;
    const int64_t deadline = esp_timer_get_time() + 45000000;
    char buffer[512];
    while (esp_timer_get_time() < deadline) {
        const auto count = http->Read(buffer, sizeof(buffer));
        if (!count || *count < 0 || static_cast<size_t>(*count) > sizeof(buffer) ||
            result.size() + *count > 64 * 1024) {
            http->Close();
            return std::unexpected("Invalid or interrupted image service response");
        }
        if (*count == 0) {
            http->Close();
            if (result.empty())
                return std::unexpected("Empty image service response");
            ESP_LOGI(TAG, "Image explanation complete: jpeg_bytes=%u, response_bytes=%u",
                     static_cast<unsigned>(total_sent), static_cast<unsigned>(result.size()));
            return result;
        }
        result.append(buffer, *count);
    }
    http->Close();
    return std::unexpected("Image service response timed out");
}

#include "usb_can_transport/fdcan_transport.hpp"
#include "usb_can_transport/rx_trace.hpp"

#include <libusb-1.0/libusb.h>

#include <cstring>
#include <chrono>
#include <iostream>
#include <utility>

namespace usb_can_transport {
namespace {
thread_local bool in_fdcan_callback = false;
constexpr uint16_t kFdcanVendorId = 0x0483;
constexpr uint16_t kFdcanProductId = 0x5740;
constexpr uint8_t kEndpointIn = 0x81;
constexpr uint8_t kEndpointOut = 0x01;
constexpr int kInterface = 1;
constexpr unsigned int kTransferTimeoutMs = 100;
constexpr unsigned int kControlTimeoutMs = 1000;
// Vendor requests understood by the firmware: 0x40 resets the USB queues and
// the pump lock, 0x42/0x43 switch the terminating resistor.
constexpr uint8_t kRequestQueueReset = 0x40;
constexpr uint8_t kRequestTerminationOff = 0x42;
constexpr uint8_t kRequestTerminationOn = 0x43;
}  // namespace

void UsbFdcan::encode_tx_header(uint8_t *out, uint16_t id, int length, uint8_t sequence)
{
    out[0] = static_cast<uint8_t>(id);
    out[1] = static_cast<uint8_t>(id >> 8);
    out[2] = 0;
    out[3] = 0;                                // Identifier, 32-bit little endian
    out[4] = 0;                                // IdType: standard
    out[5] = 0;                                // TxFrameType: data frame
    out[6] = static_cast<uint8_t>(length);     // DataLength: classic 0..8
    out[7] = 0;                                // ErrorStateIndicator: active
    out[8] = 0;                                // BitRateSwitch: off
    out[9] = 0;                                // FDFormat: classic CAN
    out[10] = sequence;                        // SequenceNumber
    out[11] = 0;                               // Reserved
}

int UsbFdcan::decode_rx_length(uint8_t dlc)
{
    switch (dlc) {
        case 0: case 1: case 2: case 3: case 4:
        case 5: case 6: case 7: case 8:
            return dlc;
        case 9: return 12;
        case 10: return 16;
        case 11: return 20;
        case 12: return 24;
        case 13: return 32;
        case 14: return 48;
        case 15: return 64;
        default: return -1;
    }
}

bool UsbFdcan::is_ack_packet(const uint8_t *bytes, int received)
{
    if (received < 2 || received > 6 || received % 2 != 0) return false;
    for (int i = 0; i < received; i += 2)
        if (bytes[i] != 0xA5) return false;
    return true;
}

UsbFdcan::UsbFdcan()
{
    int ret = libusb_init(&context_);
    if (ret != LIBUSB_SUCCESS) {
        context_ = nullptr;
        return;
    }
    openDevice();
    running_ = true;
    try {
        receiver_ = std::thread(&UsbFdcan::receiveLoop, this);
    } catch (...) {
        close();
        throw;
    }
}

bool UsbFdcan::openDevice()
{
    releaseDevice();
    handle_ = libusb_open_device_with_vid_pid(context_, kFdcanVendorId, kFdcanProductId);
    if (!handle_) return false;
    int ret = libusb_set_auto_detach_kernel_driver(handle_, 1);
    if (ret != LIBUSB_SUCCESS && ret != LIBUSB_ERROR_NOT_SUPPORTED) return false;
    ret = libusb_claim_interface(handle_, kInterface);
    if (ret != LIBUSB_SUCCESS) return false;
    claimed_ = true;
    // Reset queues and the pump lock so state left behind by a previous,
    // possibly crashed, host session cannot stall reception ("can not rx
    // when not first start" fix carried by the current firmware).
    ret = libusb_control_transfer(handle_, 0x21, kRequestQueueReset, 0, 0,
                                  nullptr, 0, kControlTimeoutMs);
    if (ret != LIBUSB_SUCCESS) return false;
    if (termination_ >= 0 && libusb_control_transfer(handle_, 0x21,
            termination_ ? kRequestTerminationOn : kRequestTerminationOff,
            0, 0, nullptr, 0, kControlTimeoutMs) != LIBUSB_SUCCESS) return false;
    session_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    ready_ = true;
    return true;
}

UsbFdcan::~UsbFdcan() { close(); }

int UsbFdcan::transmit(uint16_t id, const uint8_t *data, int length)
{
    return transmit_before(id, data, length, 0, 0);
}

int UsbFdcan::transmit_before(uint16_t id, const uint8_t *data, int length,
                             int64_t expected_session, int64_t deadline_ns)
{
    if (in_fdcan_callback) return LIBUSB_ERROR_BUSY;
    if (length < 0 || length > 8) return USB_CAN_INVALID_LENGTH;
    if (id > 0x7FF) return USB_CAN_INVALID_ID;
    if (length > 0 && !data) return USB_CAN_NULL_PTR;
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!ready_.load() || !handle_) return LIBUSB_ERROR_NO_DEVICE;
    const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (expected_session && (session_ns_ != expected_session || now > deadline_ns))
        return LIBUSB_ERROR_TIMEOUT;
    {
        std::lock_guard<std::mutex> ack_lock(ack_mutex_);
        ack_received_ = false;
    }
    std::array<uint8_t, 20> frame{};
    encode_tx_header(frame.data(), id, length, sequence_++);
    if (length) std::memcpy(frame.data() + 12, data, static_cast<size_t>(length));
    int transferred = 0;
    // Synchronous and bounded; the stack buffer outlives the call.
    const int ret = libusb_bulk_transfer(handle_, kEndpointOut, frame.data(),
                                         12 + length, &transferred, kTransferTimeoutMs);
    if (ret != LIBUSB_SUCCESS || transferred != 12 + length) {
        ready_ = false;
        return ret != LIBUSB_SUCCESS ? ret : LIBUSB_ERROR_IO;
    }
    std::unique_lock<std::mutex> ack_lock(ack_mutex_);
    const bool completed = ack_cv_.wait_for(ack_lock, std::chrono::milliseconds(100),
        [this] { return ack_received_ || !running_ || !ready_; });
    if (!completed || !ack_received_) {
        ready_ = false;  // reset queues before another command can be sent
        return LIBUSB_ERROR_TIMEOUT;
    }
    // The companion byte is firmware-defined (e.g. a sequence/credit ID),
    // not a portable error status. The reference driver releases TX credit
    // for every valid ACK regardless of that byte's value.
    return USB_CAN_OK;
}

int UsbFdcan::listen(uint16_t id, Callback callback)
{
    if (id > 0x7FF) return USB_CAN_INVALID_ID;
    if (!callback) return USB_CAN_NULL_PTR;
    std::lock_guard<std::mutex> lock(callback_mutex_);
    callbacks_[id] = std::move(callback);
    return USB_CAN_OK;
}

int UsbFdcan::set_termination(bool enable)
{
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!ready_.load() || !handle_) return LIBUSB_ERROR_NO_DEVICE;
    const int ret = libusb_control_transfer(handle_, 0x21,
                                            enable ? kRequestTerminationOn : kRequestTerminationOff,
                                            0, 0, nullptr, 0, kControlTimeoutMs);
    if (ret == LIBUSB_SUCCESS) termination_ = enable ? 1 : 0;
    return ret == LIBUSB_SUCCESS ? USB_CAN_OK : ret;
}

int UsbFdcan::listen_all(Callback callback)
{
    std::lock_guard<std::mutex> lock(callback_mutex_);
    all_callback_ = std::move(callback);
    return USB_CAN_OK;
}

void UsbFdcan::close()
{
    running_ = false;
    ready_ = false;
    ack_cv_.notify_all();
    // RX reads use a finite timeout, so the receiver exits on its own.
    if (receiver_.joinable()) receiver_.join();
    std::lock_guard<std::mutex> lock(tx_mutex_);
    ready_ = false;
    releaseDevice();
    if (context_) {
        libusb_exit(context_);
        context_ = nullptr;
    }
}

void UsbFdcan::releaseDevice()
{
    if (handle_) {
        if (claimed_) libusb_release_interface(handle_, kInterface);
        claimed_ = false;
        libusb_close(handle_);
        handle_ = nullptr;
    }
}

void UsbFdcan::receiveLoop()
{
    while (running_) {
        if (!ready_) {
            // Short interruptible retry interval, without holding the TX lock.
            std::unique_lock<std::mutex> wait_lock(ack_mutex_);
            ack_cv_.wait_for(wait_lock, std::chrono::milliseconds(500),
                             [this] { return !running_; });
            wait_lock.unlock();
            if (!running_) break;
            std::lock_guard<std::mutex> lock(tx_mutex_);
            openDevice();
            continue;
        }
        int received = 0;
        const int ret = libusb_bulk_transfer(handle_, kEndpointIn, rx_buffer_.data(),
                                             static_cast<int>(rx_buffer_.size()), &received,
                                             kTransferTimeoutMs);
        if (received > 0) bngu_can::mark_usb_read();
        if (!running_) break;
        if (received > 0 && (ret == LIBUSB_SUCCESS || ret == LIBUSB_ERROR_TIMEOUT)) {
            dispatchFrame(rx_buffer_.data(), received);
        }
        if (ret == LIBUSB_ERROR_NO_DEVICE) {
            ready_ = false;
            ack_cv_.notify_all();
        } else if (ret != LIBUSB_SUCCESS && ret != LIBUSB_ERROR_TIMEOUT &&
                   ret != LIBUSB_ERROR_INTERRUPTED) {
            // A persistent endpoint error must not busy-loop or report ready.
            ready_ = false;
            ack_cv_.notify_all();
        }
    }
}

void UsbFdcan::dispatchFrame(const uint8_t *bytes, int received)
{
    if (is_ack_packet(bytes, received)) {
        std::lock_guard<std::mutex> lock(ack_mutex_);
        // Only one frame is outstanding, so one completion is expected.
        ack_received_ = true;
        ack_cv_.notify_all();
        return;
    }
    if (received < 12) return;
    const uint32_t raw_id = static_cast<uint32_t>(bytes[0]) |
                            (static_cast<uint32_t>(bytes[1]) << 8) |
                            (static_cast<uint32_t>(bytes[2]) << 16) |
                            (static_cast<uint32_t>(bytes[3]) << 24);
    if (raw_id > 0x7FF || bytes[4] != 0 || bytes[5] != 0 ||
        bytes[8] != 0 || bytes[9] != 0) return;
    const int length = decode_rx_length(bytes[6]);
    if (length < 0 || length > 8 || 12 + length != received) return;
    const auto id = static_cast<uint16_t>(raw_id);
    Callback callback;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        const auto it = callbacks_.find(id);
        if (it != callbacks_.end()) callback = it->second;
        else callback = all_callback_;
    }
    if (callback) {
        try {
            in_fdcan_callback = true;
            callback(id, rx_buffer_.data() + 12, length);
            in_fdcan_callback = false;
        } catch (const std::exception &error) {
            in_fdcan_callback = false;
            std::cerr << "USB-FDCAN callback failed: " << error.what() << std::endl;
            ready_ = false;
            running_ = false;
        } catch (...) {
            in_fdcan_callback = false;
            ready_ = false;
            running_ = false;
        }
    }
}

}  // namespace usb_can_transport

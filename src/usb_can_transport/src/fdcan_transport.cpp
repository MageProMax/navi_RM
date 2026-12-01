#include "usb_can_transport/fdcan_transport.hpp"

#include <libusb-1.0/libusb.h>

#include <cstring>
#include <iostream>
#include <utility>

namespace usb_can_transport {
namespace {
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
        default: return 64;
    }
}

bool UsbFdcan::is_ack_packet(const uint8_t *bytes, int received)
{
    return received > 0 && received <= 6 && bytes[0] == 0xA5;
}

UsbFdcan::UsbFdcan()
{
    int ret = libusb_init(&context_);
    if (ret != LIBUSB_SUCCESS) {
        context_ = nullptr;
        return;
    }
    handle_ = libusb_open_device_with_vid_pid(context_, kFdcanVendorId, kFdcanProductId);
    if (!handle_) return;
    ret = libusb_set_auto_detach_kernel_driver(handle_, 1);
    if (ret != LIBUSB_SUCCESS && ret != LIBUSB_ERROR_NOT_SUPPORTED) return;
    ret = libusb_claim_interface(handle_, kInterface);
    if (ret != LIBUSB_SUCCESS) return;
    claimed_ = true;
    // Reset queues and the pump lock so state left behind by a previous,
    // possibly crashed, host session cannot stall reception ("can not rx
    // when not first start" fix carried by the current firmware).
    ret = libusb_control_transfer(handle_, 0x21, kRequestQueueReset, 0, 0,
                                  nullptr, 0, kControlTimeoutMs);
    if (ret != LIBUSB_SUCCESS) return;
    ready_ = true;
    running_ = true;
    try {
        receiver_ = std::thread(&UsbFdcan::receiveLoop, this);
    } catch (...) {
        close();
        throw;
    }
}

UsbFdcan::~UsbFdcan() { close(); }

int UsbFdcan::transmit(uint16_t id, const uint8_t *data, int length)
{
    if (length < 0 || length > 8) return USB_CAN_INVALID_LENGTH;
    if (id > 0x7FF) return USB_CAN_INVALID_ID;
    if (length > 0 && !data) return USB_CAN_NULL_PTR;
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (!ready_.load() || !handle_) return LIBUSB_ERROR_NO_DEVICE;
    std::array<uint8_t, 20> frame{};
    encode_tx_header(frame.data(), id, length, sequence_++);
    if (length) std::memcpy(frame.data() + 12, data, static_cast<size_t>(length));
    int transferred = 0;
    // Synchronous and bounded; the stack buffer outlives the call.
    const int ret = libusb_bulk_transfer(handle_, kEndpointOut, frame.data(),
                                         12 + length, &transferred, kTransferTimeoutMs);
    if (ret == LIBUSB_ERROR_NO_DEVICE) ready_ = false;
    if (ret != LIBUSB_SUCCESS) return ret;
    return transferred == 12 + length ? USB_CAN_OK : LIBUSB_ERROR_IO;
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
    if (!ready_.load() || !handle_) return LIBUSB_ERROR_NO_DEVICE;
    const int ret = libusb_control_transfer(handle_, 0x21,
                                            enable ? kRequestTerminationOn : kRequestTerminationOff,
                                            0, 0, nullptr, 0, kControlTimeoutMs);
    return ret == LIBUSB_SUCCESS ? USB_CAN_OK : ret;
}

void UsbFdcan::close()
{
    running_ = false;
    ready_ = false;
    // RX reads use a finite timeout, so the receiver exits on its own.
    if (receiver_.joinable()) receiver_.join();
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (handle_) {
        if (claimed_) libusb_release_interface(handle_, kInterface);
        claimed_ = false;
        libusb_close(handle_);
        handle_ = nullptr;
    }
    if (context_) {
        libusb_exit(context_);
        context_ = nullptr;
    }
}

void UsbFdcan::receiveLoop()
{
    while (running_) {
        int received = 0;
        const int ret = libusb_bulk_transfer(handle_, kEndpointIn, rx_buffer_.data(),
                                             static_cast<int>(rx_buffer_.size()), &received,
                                             kTransferTimeoutMs);
        if (!running_) break;
        if (received > 0 && (ret == LIBUSB_SUCCESS || ret == LIBUSB_ERROR_TIMEOUT)) {
            dispatchFrame(rx_buffer_.data(), received);
        }
        if (ret == LIBUSB_ERROR_NO_DEVICE) {
            ready_ = false;
            running_ = false;
        } else if (ret != LIBUSB_SUCCESS && ret != LIBUSB_ERROR_TIMEOUT &&
                   ret != LIBUSB_ERROR_INTERRUPTED) {
            // A persistent endpoint error must not busy-loop or report ready.
            ready_ = false;
            running_ = false;
        }
    }
}

void UsbFdcan::dispatchFrame(const uint8_t *bytes, int received)
{
    if (is_ack_packet(bytes, received)) return;  // flow-control only
    if (received < 12) return;
    const uint32_t raw_id = static_cast<uint32_t>(bytes[0]) |
                            (static_cast<uint32_t>(bytes[1]) << 8) |
                            (static_cast<uint32_t>(bytes[2]) << 16) |
                            (static_cast<uint32_t>(bytes[3]) << 24);
    if (bytes[4] != 0) return;  // extended ids are outside this classic stack
    const int length = decode_rx_length(bytes[7]);
    if (12 + length > received) return;  // truncated payload
    const auto id = static_cast<uint16_t>(raw_id);
    if (id > 0x7FF) return;
    Callback callback;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        const auto it = callbacks_.find(id);
        if (it != callbacks_.end()) callback = it->second;
    }
    if (callback) {
        try {
            callback(id, rx_buffer_.data() + 12, length);
        } catch (const std::exception &error) {
            std::cerr << "USB-FDCAN callback failed: " << error.what() << std::endl;
            ready_ = false;
            running_ = false;
        } catch (...) {
            ready_ = false;
            running_ = false;
        }
    }
}

}  // namespace usb_can_transport

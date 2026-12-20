#pragma once

#include "usb_can_transport/fdcan_transport.hpp"
#include "usb_can_transport/shared_socketcan.hpp"
#include <memory>
#include <iostream>

namespace usb_can_transport {

// Bridge-only physical owner. Legacy direct-mode UsbCan behaviour is retained;
// retry and command-session handling for that card live here, outside its driver.
class BridgeDevice {
public:
    explicit BridgeDevice(const std::string& card)
        : automatic_(card == "auto"), legacy_(card == "usb_can_v2") {
        if (automatic_) select_auto();
        else if (card == "usb_fdcan") modern_ = std::make_unique<UsbFdcan>();
        else if (legacy_) reopen_legacy();
        else throw std::invalid_argument("physical card must be auto, usb_can_v2 or usb_fdcan");
    }
    ~BridgeDevice() { close(); }
    void listen_all(Decoder::Callback callback) {
        std::lock_guard<std::mutex> lock(mutex_);
        callback_ = std::move(callback);
        if (modern_) modern_->listen_all(callback_);
        if (old_) old_->listen_all(callback_);
    }
    // Called by the bridge main loop. The V3 driver already retries internally.
    void tick() {
        // TX may be waiting for an ACK. Do not stall the bridge poll/health loop.
        std::unique_lock<std::mutex> operation(operation_mutex_, std::try_to_lock);
        if (!operation.owns_lock()) return;
        std::lock_guard<std::mutex> lock(mutex_);
        if (automatic_) {
            // Do not preempt a healthy connection when another card is plugged in.
            if (!closed_ && !ready_unlocked() && bngu_can::now_ns() >= next_retry_)
                select_auto();
            return;
        }
        if (!closed_ && legacy_ && (!old_ || !old_->ready()) &&
            bngu_can::now_ns() >= next_retry_) reopen_legacy();
    }
    bool ready() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return !closed_ && ready_unlocked();
    }
    std::string selected_card() const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (modern_) return "usb_fdcan";
        if (old_) return "usb_can_v2";
        return "";
    }
    int64_t session_ns() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return modern_ ? modern_->session_ns() : session_;
    }
    int transmit_before(uint16_t id, const uint8_t* data, int length,
                        int64_t expected_session, int64_t deadline) {
        // Keep driver lifetime/session changes serialized, but release the state
        // lock before USB I/O. ready()/session_ns() remain responsive during ACK waits.
        std::lock_guard<std::mutex> operation(operation_mutex_);
        UsbFdcan* modern = nullptr;
        UsbCan* old = nullptr;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (closed_) return LIBUSB_ERROR_NO_DEVICE;
            modern = modern_.get();
            old = old_.get();
            if (!modern && (!old || !old->ready())) return LIBUSB_ERROR_NO_DEVICE;
            if (!modern && (expected_session != session_ || bngu_can::now_ns() > deadline))
                return LIBUSB_ERROR_TIMEOUT;
        }
        if (modern) return modern->transmit_before(id, data, length, expected_session, deadline);
        // Old card has no V3 ACK protocol: success here means full USB write.
        const int result = old->transmit(id, data, length);
        if (result != USB_CAN_OK) {
            old->close();
            std::lock_guard<std::mutex> lock(mutex_);
            session_ = 0;
            next_retry_ = bngu_can::now_ns() + 500000000;
        }
        return result;
    }
    void close() {
        std::lock_guard<std::mutex> operation(operation_mutex_);
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
        if (modern_) modern_->close();
        if (old_) old_->close();
    }
private:
    bool ready_unlocked() const {
        return modern_ ? modern_->ready() : old_ && old_->ready();
    }
    void select_auto() {
        // Stop any previous driver's background retry before selecting a new type.
        modern_.reset();
        old_.reset();
        session_ = 0;
        next_retry_ = bngu_can::now_ns() + 500000000;
        bool found_old = false, found_new = false;
        libusb_context* context = nullptr;
        if (libusb_init(&context) != LIBUSB_SUCCESS) return;
        libusb_device** devices = nullptr;
        const auto count = libusb_get_device_list(context, &devices);
        for (ssize_t i = 0; i < count; ++i) {
            libusb_device_descriptor descriptor{};
            if (libusb_get_device_descriptor(devices[i], &descriptor) != LIBUSB_SUCCESS) continue;
            found_old |= descriptor.idVendor == 0x1a86 && descriptor.idProduct == 0x55d3;
            found_new |= descriptor.idVendor == 0x0483 && descriptor.idProduct == 0x5740;
        }
        if (count >= 0) libusb_free_device_list(devices, 1);
        libusb_exit(context);
        if (found_new) {
            modern_ = std::make_unique<UsbFdcan>();
            modern_->listen_all(callback_);
        } else if (found_old) reopen_legacy();
        next_retry_ = bngu_can::now_ns() + 500000000;
        const auto selected = modern_ ? "usb_fdcan" : old_ ? "usb_can_v2" : "waiting";
        if (last_selection_ != selected) {
            std::cerr << "bridge auto: " << selected << '\n';
            last_selection_ = selected;
        }
    }
    // No driver callback calls back into this class; joining under mutex_ is safe.
    void reopen_legacy() {
        old_.reset();
        session_ = 0;
        old_ = std::make_unique<UsbCan>();
        old_->listen_all(callback_);
        if (old_->ready()) session_ = bngu_can::now_ns();
        next_retry_ = bngu_can::now_ns() + 500000000;
    }
    bool automatic_ = false, legacy_ = false, closed_ = false;
    std::string last_selection_;
    mutable std::mutex mutex_;
    std::mutex operation_mutex_;
    std::unique_ptr<UsbCan> old_;
    std::unique_ptr<UsbFdcan> modern_;
    Decoder::Callback callback_;
    int64_t session_ = 0, next_retry_ = 0;
};
}  // namespace usb_can_transport

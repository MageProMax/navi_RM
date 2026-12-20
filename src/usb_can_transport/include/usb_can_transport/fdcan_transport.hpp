#pragma once

#include "usb_can_transport/can_card.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <unordered_map>

struct libusb_context;
struct libusb_device_handle;

namespace usb_can_transport {

// Synchronous transport for the 2025 card (STM32G431 USB-CDC, VID:PID
// 0483:5740). Wire format is a 12-byte little-endian header followed by the
// payload; the header fields are assembled byte-wise, never through padded
// structs. The device answers every accepted transmission with a short ACK
// packet (0xA5, firmware-defined ID). Only one CAN transmission may be
// outstanding; transmit waits for TX credit with a bounded timeout.
// Classic standard data frames only, matching the 0x120/0x153/0x155 traffic
// of this stack.
class UsbFdcan final : public CanCard {
public:
    UsbFdcan();
    ~UsbFdcan() override;

    // Call from the control thread, not from a listen callback (the RX
    // thread must remain available to consume completion ACKs).
    int transmit(uint16_t id, const uint8_t *data, int length) override;
    int transmit_before(uint16_t id, const uint8_t* data, int length,
                        int64_t expected_session, int64_t deadline_ns);
    int listen(uint16_t id, Callback callback) override;
    int listen_all(Callback callback);
    int64_t session_ns() const { return session_ns_.load(); }
    // Vendor requests 0x43 (enable) / 0x42 (disable). The card forgets the
    // setting at power cycle; firmwares built with the termination-on
    // default keep it closed regardless.
    int set_termination(bool enable) override;
    bool ready() const override { return ready_.load(); }
    void close() override;

    // Wire-format helpers, exposed for unit testing.
    static void encode_tx_header(uint8_t *out, uint16_t id, int length, uint8_t sequence);
    static int decode_rx_length(uint8_t dlc);
    static bool is_ack_packet(const uint8_t *bytes, int received);

private:
    bool openDevice();  // caller owns tx_mutex_, except during construction
    void releaseDevice();
    void receiveLoop();
    void dispatchFrame(const uint8_t *bytes, int received);

    libusb_context *context_ = nullptr;
    libusb_device_handle *handle_ = nullptr;
    bool claimed_ = false;
    std::atomic<bool> running_{false};
    std::atomic<bool> ready_{false};
    uint8_t sequence_ = 0;
    std::thread receiver_;
    std::mutex tx_mutex_;
    std::mutex callback_mutex_;
    std::mutex ack_mutex_;
    std::condition_variable ack_cv_;
    bool ack_received_ = false;
    int termination_ = -1;  // preserve an explicit setting after reconnect
    std::unordered_map<uint16_t, Callback> callbacks_;
    Callback all_callback_;
    std::atomic<int64_t> session_ns_{0};
    std::array<uint8_t, 256> rx_buffer_{};
};

}  // namespace usb_can_transport

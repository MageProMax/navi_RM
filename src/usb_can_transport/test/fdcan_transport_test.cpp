// Wire-format and lifecycle tests for the 2025 card backend, using the same
// link-time libusb substitution approach as transport_test.cpp.
#include "usb_can_transport/can_card.hpp"
#include "usb_can_transport/fdcan_transport.hpp"

#include <atomic>
#include <cstring>
#include <deque>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace usb_can_transport;

namespace fake {
std::atomic<int> fail_stage{0};
std::atomic<bool> unplugged{false};
std::atomic<bool> old_card{false};
std::atomic<unsigned> present_mask{0}; // descriptor enumeration: bit0 old, bit1 V3
std::atomic<bool> enum_error{false};
std::atomic<int> ack_mode{0};  // 0: echo sequence, 1: batched, 2: no reply, 3: V3 fixed zero
std::mutex mutex;
std::deque<std::vector<uint8_t>> rx;
std::vector<std::vector<uint8_t>> tx;
std::function<void(const unsigned char*, int)> on_transmit;
void reset()
{
    fail_stage = 0;
    unplugged = false;
    old_card = false;
    present_mask = 0;
    enum_error = false;
    ack_mode = 0;
    std::lock_guard<std::mutex> lock(mutex);
    rx.clear();
    tx.clear();
}
}  // namespace fake

extern "C" {
int libusb_init(libusb_context **c)
{
    if (fake::fail_stage == 1) return LIBUSB_ERROR_OTHER;
    *c = reinterpret_cast<libusb_context *>(1);
    return 0;
}
void libusb_exit(libusb_context *) {}
libusb_device_handle *libusb_open_device_with_vid_pid(libusb_context *, uint16_t vid, uint16_t pid)
{
    if (fake::fail_stage == 2 || fake::unplugged) return nullptr;
    if (fake::old_card) {
        if (vid != 0x1a86 || pid != 0x55d3) return nullptr;
    } else if (vid != 0x0483 || pid != 0x5740) return nullptr;
    return reinterpret_cast<libusb_device_handle *>(1);
}
void libusb_close(libusb_device_handle *) {}
int libusb_kernel_driver_active(libusb_device_handle *, int) { return 0; }
int libusb_detach_kernel_driver(libusb_device_handle *, int) { return LIBUSB_SUCCESS; }
int libusb_attach_kernel_driver(libusb_device_handle *, int) { return LIBUSB_SUCCESS; }
int libusb_set_auto_detach_kernel_driver(libusb_device_handle *, int)
{
    return fake::fail_stage == 3 ? LIBUSB_ERROR_OTHER : LIBUSB_SUCCESS;
}
int libusb_claim_interface(libusb_device_handle *, int)
{
    return fake::fail_stage == 4 ? LIBUSB_ERROR_BUSY : LIBUSB_SUCCESS;
}
int libusb_release_interface(libusb_device_handle *, int) { return LIBUSB_SUCCESS; }
int libusb_control_transfer(libusb_device_handle *, uint8_t, uint8_t request, uint16_t, uint16_t,
                            unsigned char *data, uint16_t length, unsigned int)
{
    if (fake::old_card && request == 0x20 && length == 7 && data && data[6] == 8)
        return fake::fail_stage == 5 ? 6 : length;
    if (length == 0 && (request == 0x40 || request == 0x42 || request == 0x43)) {
        return fake::fail_stage == 5 ? LIBUSB_ERROR_IO : LIBUSB_SUCCESS;
    }
    return LIBUSB_ERROR_INVALID_PARAM;
}
int libusb_bulk_transfer(libusb_device_handle *, unsigned char endpoint, unsigned char *buffer,
                         int length, int *actual, unsigned int timeout)
{
    if (timeout == 0) throw std::runtime_error("unbounded USB timeout");
    *actual = 0;
    if (fake::unplugged) return LIBUSB_ERROR_NO_DEVICE;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (endpoint == (fake::old_card ? 0x82 : 0x81)) {
        std::lock_guard<std::mutex> lock(fake::mutex);
        if (fake::rx.empty()) return LIBUSB_SUCCESS;
        const auto &frame = fake::rx.front();
        const int count = static_cast<int>(frame.size()) < length
                              ? static_cast<int>(frame.size())
                              : length;
        std::memcpy(buffer, frame.data(), static_cast<size_t>(count));
        *actual = count;
        fake::rx.pop_front();
        return LIBUSB_SUCCESS;
    }
    if (endpoint == (fake::old_card ? 0x02 : 0x01)) {
        std::lock_guard<std::mutex> lock(fake::mutex);
        fake::tx.emplace_back(buffer, buffer + length);
        if (!fake::old_card && fake::ack_mode == 0)
            fake::rx.push_back({0xA5, buffer[10]});
        else if (!fake::old_card && fake::ack_mode == 1)
            fake::rx.push_back({0xA5, 0x00, 0xA5, 0x80, 0xA5, 0xFF});
        else if (!fake::old_card && fake::ack_mode == 3)
            fake::rx.push_back({0xA5, 0x00});
        *actual = length;
        if (fake::on_transmit) fake::on_transmit(buffer, length);
        return LIBUSB_SUCCESS;
    }
    return LIBUSB_ERROR_OTHER;
}
ssize_t libusb_get_device_list(libusb_context *, libusb_device ***list)
{
    if (fake::enum_error) { *list = nullptr; return LIBUSB_ERROR_IO; }
    static libusb_device* devices[3]{};
    int count = 0;
    if (fake::present_mask & 1) devices[count++] = reinterpret_cast<libusb_device*>(1);
    if (fake::present_mask & 2) devices[count++] = reinterpret_cast<libusb_device*>(2);
    devices[count] = nullptr;
    *list = devices;
    return count;
}
void libusb_free_device_list(libusb_device **, int) {}
int libusb_get_device_descriptor(libusb_device *device, libusb_device_descriptor *descriptor)
{
    descriptor->idVendor = reinterpret_cast<uintptr_t>(device) == 1 ? 0x1a86 : 0x0483;
    descriptor->idProduct = reinterpret_cast<uintptr_t>(device) == 1 ? 0x55d3 : 0x5740;
    return LIBUSB_SUCCESS;
}
}

namespace {
int failures = 0;
void require(bool condition, const char *message)
{
    if (!condition) {
        ++failures;
        std::cerr << "FAIL: " << message << std::endl;
    }
}

std::vector<uint8_t> data_frame(uint32_t id, const std::vector<uint8_t> &payload)
{
    std::vector<uint8_t> frame(12 + payload.size(), 0);
    frame[0] = static_cast<uint8_t>(id);
    frame[1] = static_cast<uint8_t>(id >> 8);
    frame[2] = static_cast<uint8_t>(id >> 16);
    frame[3] = static_cast<uint8_t>(id >> 24);
    frame[6] = static_cast<uint8_t>(payload.size());
    std::memcpy(frame.data() + 12, payload.data(), payload.size());
    return frame;
}

void test_wire_format()
{
    uint8_t header[12];
    UsbFdcan::encode_tx_header(header, 0x123, 8, 0x2A);
    require(header[0] == 0x23 && header[1] == 0x01, "tx header id is little endian");
    require(header[4] == 0 && header[5] == 0 && header[6] == 8, "tx header classic data frame");
    require(header[7] == 0 && header[8] == 0 && header[9] == 0, "tx header flags clear");
    require(header[10] == 0x2A && header[11] == 0, "tx header sequence and reserved");
    require(UsbFdcan::decode_rx_length(8) == 8, "classic dlc decodes directly");
    require(UsbFdcan::decode_rx_length(13) == 32, "fd dlc 13 decodes to 32 bytes");
    require(UsbFdcan::decode_rx_length(16) == -1, "invalid dlc rejected");
    const uint8_t malformed_ack[] = {0xA5, 0, 0, 0};
    require(!UsbFdcan::is_ack_packet(malformed_ack, 4), "malformed ack rejected");
    const uint8_t ack[] = {0xA5, 0x00, 0xA5, 0x01};
    require(UsbFdcan::is_ack_packet(ack, 4), "ack packet recognized");
    const uint8_t not_ack[] = {0xA5, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    require(!UsbFdcan::is_ack_packet(not_ack, 13), "data frame is not an ack");
}

void test_transmit()
{
    fake::reset();
    UsbFdcan card;
    require(card.ready(), "card becomes ready with a healthy device");
    const uint8_t payload[] = {1, 2, 3, 4, 5, 6, 7, 8};
    require(card.transmit_before(0x120, payload, 8, card.session_ns(), 1) == LIBUSB_ERROR_TIMEOUT,
            "expired bridge command never reaches USB");
    require(card.transmit_before(0x120, payload, 8, card.session_ns() + 1, INT64_MAX) == LIBUSB_ERROR_TIMEOUT,
            "old-session command never reaches USB");
    require(card.transmit(0x120, payload, 8) == USB_CAN_OK, "transmit reports success");
    {
        std::lock_guard<std::mutex> lock(fake::mutex);
        require(fake::tx.size() == 1, "one frame hit the wire");
        if (fake::tx.size() == 1) {
            const auto &frame = fake::tx.front();
            require(frame.size() == 20, "wire frame is header plus payload");
            require(frame[0] == 0x20 && frame[1] == 0x01, "wire frame id 0x120 little endian");
            require(frame[6] == 8 && std::memcmp(frame.data() + 12, payload, 8) == 0,
                    "wire frame payload intact");
        }
    }
    require(card.transmit(0x120, payload, 9) == USB_CAN_INVALID_LENGTH, "oversized rejected");
    require(card.transmit(0x800, payload, 8) == USB_CAN_INVALID_ID, "extended id rejected");
    require(card.transmit(0x120, nullptr, 8) == USB_CAN_NULL_PTR, "null payload rejected");
    require(card.set_termination(true) == USB_CAN_OK, "termination request accepted");
    card.close();
}

void test_receive_dispatch()
{
    fake::reset();
    UsbFdcan card;
    std::mutex received_mutex;
    std::vector<std::pair<uint16_t, std::vector<uint8_t>>> received;
    std::atomic<int> forwarded{0};
    card.listen_all([&](uint16_t id, uint8_t*, int n) { if (id == 0x201 && n == 1) ++forwarded; });
    card.listen(0x153, [&](uint16_t id, uint8_t *data, int length) {
        require(card.transmit(0x120, data, length) == LIBUSB_ERROR_BUSY,
                "callback send fails immediately without waiting on itself");
        std::lock_guard<std::mutex> lock(received_mutex);
        received.emplace_back(id, std::vector<uint8_t>(data, data + length));
    });
    {
        std::lock_guard<std::mutex> lock(fake::mutex);
        fake::rx.push_back(data_frame(0x153, {9, 8, 7, 6, 5, 4, 3, 2}));
        fake::rx.push_back({0xA5, 0x00});                        // flow-control ack
        fake::rx.push_back(data_frame(0x201, {1}));              // not subscribed
        auto high_id = data_frame(0x10000153, {1,2,3,4,5,6,7,8});
        fake::rx.push_back(high_id);
        for (int field : {4, 5, 8, 9}) {
            auto invalid = data_frame(0x153, {1,2,3,4,5,6,7,8});
            invalid[field] = 1;
            fake::rx.push_back(invalid);
        }
        auto invalid_dlc = data_frame(0x153, {1,2,3,4,5,6,7,8});
        invalid_dlc[6] = 16;
        fake::rx.push_back(invalid_dlc);
        std::vector<uint8_t> truncated = data_frame(0x153, {1, 2, 3, 4, 5, 6, 7, 8});
        truncated.resize(15);                                     // payload cut short
        fake::rx.push_back(std::move(truncated));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    std::lock_guard<std::mutex> lock(received_mutex);
    require(received.size() == 1, "only the subscribed intact frame is dispatched");
    require(forwarded == 1, "bridge catch-all receives unsubscribed standard frames");
    if (received.size() == 1) {
        require(received[0].first == 0x153, "dispatch carries the frame id");
        require(received[0].second == std::vector<uint8_t>({9, 8, 7, 6, 5, 4, 3, 2}),
                "dispatch carries the payload");
    }
    card.close();
}

void test_reconnect_and_ack()
{
    fake::reset();
    fake::fail_stage = 2;
    UsbFdcan card;
    require(!card.ready(), "startup without card is unready");
    fake::fail_stage = 0;
    for (int i = 0; i < 150 && !card.ready(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    require(card.ready(), "card connected after startup is opened");
    const uint8_t payload[8] = {};
    for (int i = 0; i < 258; ++i)
        require(card.transmit(0x120, payload, 8) == USB_CAN_OK,
                "ACK IDs 0..255 and sequence wrap must all release TX credit");
    fake::ack_mode = 1;
    require(card.transmit(0x120, payload, 8) == USB_CAN_OK,
            "batched ACK companion bytes are not error statuses");
    fake::ack_mode = 2;
    require(card.transmit(0x120, payload, 8) == LIBUSB_ERROR_TIMEOUT, "missing ACK times out");
    fake::ack_mode = 0;
    for (int i = 0; i < 150 && !card.ready(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    require(card.ready(), "ACK timeout resets the device");
    require(card.transmit(0x120, payload, 8) == USB_CAN_OK, "transmit after reset");
    std::atomic<int> received{0};
    card.listen(0x153, [&](uint16_t, uint8_t *, int length) { if (length == 8) ++received; });
    fake::unplugged = true;
    for (int i = 0; i < 100 && card.ready(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    require(!card.ready(), "disconnect clears ready");
    fake::fail_stage = 2;
    fake::unplugged = false;
    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    require(!card.ready(), "failed reopen stays unready");
    fake::fail_stage = 0;
    for (int i = 0; i < 150 && !card.ready(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    require(card.ready(), "replug reconnects");
    {
        std::lock_guard<std::mutex> lock(fake::mutex);
        fake::rx.push_back(data_frame(0x153, {1,2,3,4,5,6,7,8}));
    }
    for (int i = 0; i < 100 && received == 0; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    require(received == 1, "subscriptions survive reconnect");
    card.close();
}

void test_open_failures()
{
    fake::fail_stage = 2;
    {
        UsbFdcan card;
        require(!card.ready(), "open failure leaves the card unready");
    }
    fake::fail_stage = 4;
    {
        UsbFdcan card;
        require(!card.ready(), "claim failure leaves the card unready");
    }
    fake::fail_stage = 5;
    {
        UsbFdcan card;
        require(!card.ready(), "queue-reset rejection leaves the card unready");
    }
}

void test_factory()
{
    fake::reset();
    require(open_can_card("nonsense") == nullptr, "unknown type returns nullptr");
    auto fd = open_can_card("usb_fdcan");
    require(fd && fd->ready(), "explicit fdcan type opens the 2025 card");
    auto fallback = open_can_card("auto");
    require(fallback != nullptr, "auto returns a card even with an empty bus");
    require(!fallback->ready(), "auto falls back to the 2023 card, which is absent");
}
}  // namespace

int main()
{
    test_wire_format();
    test_transmit();
    test_receive_dispatch();
    test_open_failures();
    test_reconnect_and_ack();
    test_factory();
    if (failures == 0) std::cout << "fdcan_transport_test passed" << std::endl;
    return failures == 0 ? 0 : 1;
}

#define main unused_fdcan_tests_main
#include "fdcan_transport_test.cpp"
#undef main
#include "usb_can_transport/bridge_device.hpp"

int main() {
    fake::reset();
    fake::old_card = true;
    fake::fail_stage = 2;
    usb_can_transport::BridgeDevice device("usb_can_v2");
    require(!device.ready(), "legacy missing at startup");
    fake::fail_stage = 0;
    auto wait_ready = [&] {
        for (int i = 0; i < 150 && !device.ready(); ++i) {
            device.tick();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(device.ready(), "legacy reconnect becomes ready");
    };
    wait_ready();
    const auto first_session = device.session_ns();
    uint8_t data[8]{};
    require(device.transmit_before(0x120, data, 8, first_session, 1) == LIBUSB_ERROR_TIMEOUT,
            "legacy expired command rejected");
    require(device.transmit_before(0x120, data, 8, first_session + 1, INT64_MAX) == LIBUSB_ERROR_TIMEOUT,
            "legacy wrong session rejected");
    require(device.transmit_before(0x120, data, 8, first_session, INT64_MAX) == USB_CAN_OK,
            "legacy write does not wait for V3 ACK");
    std::atomic<int> received{0};
    device.listen_all([&](uint16_t id, uint8_t*, int n) { if (id == 0x153 && n == 8) ++received; });
    fake::unplugged = true;
    for (int i = 0; i < 100 && device.ready(); ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    require(!device.ready(), "legacy disconnect detected");
    fake::unplugged = false;
    wait_ready();
    require(device.session_ns() > first_session, "legacy reconnect changes session");
    require(device.transmit_before(0x120, data, 8, first_session, INT64_MAX) == LIBUSB_ERROR_TIMEOUT,
            "legacy pre-disconnect command rejected after reopen");
    {
        std::lock_guard<std::mutex> lock(fake::mutex);
        std::vector<uint8_t> frame(9, 0xFF);
        frame.insert(frame.end(), {0x8F, 0x01, 0x53});
        frame.insert(frame.end(), 8, 0);
        fake::rx.push_back(std::move(frame));
    }
    for (int i = 0; i < 100 && received == 0; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    require(received == 1, "legacy catch-all subscription survives reopen");
    device.close();
    require(!device.ready(), "legacy closed state");
    fake::reset();
    {
        BridgeDevice automatic("auto");
        require(!automatic.ready() && automatic.selected_card().empty(), "auto waits without a card");
        auto wait_auto = [&] {
            for (int i = 0; i < 150 && !automatic.ready(); ++i) {
                automatic.tick();
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            require(automatic.ready(), "auto opens detected card");
        };
        fake::old_card = true;
        fake::present_mask = 1;
        wait_auto();
        require(automatic.selected_card() == "usb_can_v2", "auto detects old card");
        const auto old_session = automatic.session_ns();
        std::atomic<int> auto_received{0};
        automatic.listen_all([&](uint16_t id, uint8_t*, int n) {
            if (id == 0x153 && n == 8) ++auto_received;
        });
        fake::present_mask = 3;
        automatic.tick();
        require(automatic.selected_card() == "usb_can_v2" && automatic.session_ns() == old_session,
                "plugging V3 does not preempt healthy old card");
        fake::unplugged = true;
        for (int i = 0; i < 100 && automatic.ready(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        require(!automatic.ready(), "auto detects disconnection");
        fake::old_card = false;
        fake::unplugged = false;
        fake::ack_mode = 3;
        wait_auto();
        require(automatic.selected_card() == "usb_fdcan", "both present prefers V3 after disconnect");
        require(automatic.session_ns() > old_session, "card-type switch creates new session");
        require(automatic.transmit_before(0x120, data, 8, old_session, INT64_MAX) == LIBUSB_ERROR_TIMEOUT,
                "pre-switch command rejected");
        {
            std::lock_guard<std::mutex> lock(fake::mutex);
            fake::rx.push_back(data_frame(0x153, {0,0,0,0,0,0,0,0}));
        }
        for (int i = 0; i < 100 && auto_received == 0; ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        require(auto_received == 1, "auto switch retains RX subscription");
        fake::unplugged = true;
        for (int i = 0; i < 100 && automatic.ready(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        require(!automatic.ready(), "auto detects V3 removal");
        fake::present_mask = 0;
        for (int i = 0; i < 150 && !automatic.selected_card().empty(); ++i) {
            automatic.tick();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(!automatic.ready() && automatic.selected_card().empty(), "auto returns to waiting after removal");
        fake::old_card = true;
        fake::present_mask = 1;
        fake::unplugged = false;
        wait_auto();
        require(automatic.selected_card() == "usb_can_v2", "auto switches from V3 back to old card");
        automatic.close();
    }
    fake::reset();
    fake::present_mask = 3;
    {
        BridgeDevice automatic("auto");
        require(automatic.ready() && automatic.selected_card() == "usb_fdcan",
                "both present at startup selects V3");
    }
    fake::reset();
    fake::present_mask = 2;
    fake::enum_error = true;
    {
        BridgeDevice automatic("auto");
        require(!automatic.ready() && automatic.selected_card().empty(),
                "enumeration failure must not guess old card");
        fake::enum_error = false;
        for (int i = 0; i < 150 && !automatic.ready(); ++i) {
            automatic.tick();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        require(automatic.ready() && automatic.selected_card() == "usb_fdcan",
                "auto recovers from enumeration error");
    }
    std::cout << "bridge_device_test passed" << std::endl;
    return failures == 0 ? 0 : 1;
}

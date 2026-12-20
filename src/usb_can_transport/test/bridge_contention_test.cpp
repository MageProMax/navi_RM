// Deterministic regression: withhold ACK, then probe the management path.
#define main unused_fdcan_tests_main
#include "fdcan_transport_test.cpp"
#undef main
#include "usb_can_transport/bridge_device.hpp"
#include <future>

void probe_management(bool legacy, bool check) {
    fake::reset();
    fake::old_card = legacy;
    fake::ack_mode = 2;
    std::atomic<bool> submitted{false};
    fake::on_transmit = [&](const unsigned char*, int) {
        submitted = true;
        // Legacy has no ACK; inject a slow but bounded USB OUT instead.
        if (legacy) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    };
    BridgeDevice device(legacy ? "usb_can_v2" : "usb_fdcan");
    const auto session = device.session_ns();
    const uint8_t bytes[8]{};
    auto sender = std::async(std::launch::async, [&] {
        return device.transmit_before(0x120, bytes, 8, session, INT64_MAX);
    });
    for (int i = 0; i < 100 && !submitted; ++i) {
        if (!submitted) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(submitted, "TX reached mock USB");
    const auto begin = bngu_can::now_ns();
    // These are called by the production bridge main/health loop.
    (void)device.ready();
    (void)device.session_ns();
    device.tick();
    const auto elapsed = bngu_can::now_ns() - begin;
    const bool still_waiting = sender.wait_for(std::chrono::milliseconds(0)) == std::future_status::timeout;
    std::cout << (legacy ? "usb_can_v2" : "usb_fdcan") << ',' << elapsed << ',' << still_waiting << '\n';
    // No flag: record the old baseline as well as the candidate. --check: regression gate.
    if (check) require(still_waiting, "management must finish while TX is still waiting");
    require(sender.get() == (legacy ? USB_CAN_OK : LIBUSB_ERROR_TIMEOUT), "bounded TX result preserved");
    require(device.ready() == legacy, "ACK timeout goes offline; slow legacy success stays ready");
    device.close();
    fake::on_transmit = {};
}

int main(int argc, char**) {
    std::cout << "card,management_ns,tx_still_waiting\n";
    probe_management(false, argc > 1);
    probe_management(true, argc > 1);
    return failures ? 1 : 0;
}

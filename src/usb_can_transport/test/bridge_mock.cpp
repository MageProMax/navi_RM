// Reuse link-time USB substitution; production bridge and SocketCAN are unchanged.
#define main unused_fdcan_tests_main
#include "fdcan_transport_test.cpp"
#undef main
#define main bridge_main
#include "../src/usb_can_bridge.cpp"
#undef main

int main(int argc, char** argv) {
    fake::reset();
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--card" && std::string(argv[i + 1]) == "usb_can_v2")
            fake::old_card = true;
    if (const char* card = std::getenv("BNGU_MOCK_CARD"))
        fake::old_card = std::string(card) == "usb_can_v2";
    fake::present_mask = fake::old_card ? 1 : 2;
    fake::ack_mode = 3; // Match the checked-in V3 firmware, not a sequence-echo protocol.
    fake::on_transmit = [](const unsigned char* bytes, int length) {
        if (fake::old_card) {
            if (length != 10 || bytes[0] != 1 || bytes[1] != 0x20)
                throw std::runtime_error("legacy TX must use big-endian ID and 8-byte payload");
            std::vector<uint8_t> reply(9, 0xFF);
            reply.insert(reply.end(), {0x8F, 0x01, 0x53});
            reply.insert(reply.end(), bytes + 2, bytes + length);
            fake::rx.push_back(std::move(reply));
            return;
        }
        if (length != 20 || bytes[0] != 0x20 || bytes[1] != 1 || bytes[6] != 8)
            throw std::runtime_error("V3 TX must use 12-byte little-endian header");
        // Simulate MCU telemetry echo, deliberately using a different RX ID.
        fake::rx.push_back(data_frame(0x153,
            std::vector<uint8_t>(bytes + 12, bytes + length)));
    };
    return bridge_main(argc, argv);
}

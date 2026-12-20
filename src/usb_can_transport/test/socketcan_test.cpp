#include "usb_can_transport/shared_socketcan.hpp"
#include "usb_can_transport/bridge_queue.hpp"
#include <array>
#include <iostream>
#include <cstdlib>

void require(bool ok, const char* description) {
    if (!ok) throw std::runtime_error(description);
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    try {
        bngu_can::BridgeQueue queue;
        can_frame a{}; a.can_id = 0x120; a.len = 8; a.data[0] = 1;
        require(queue.push({a, 1, {true, 100}}), "enqueue latest");
        a.data[0] = 2;
        require(queue.push({a, 2, {true, 100}}), "replace latest");
        bngu_can::Pending pending{};
        require(queue.pop(pending) && pending.frame.data[0] == 2, "latest replacement");
        for (int i = 0; i < 64; ++i) require(queue.push({a, i, {false, 100}}), "FIFO capacity");
        require(!queue.push({a, 65, {false, 100}}), "bounded FIFO");
        require(queue.clear() == 64, "clear backlog");
        queue.stop();
        require(!queue.pop(pending), "shutdown wakes consumer");

        bngu_can::Client first(argv[1]), second(argv[1]);
        std::atomic<int> count_a{0}, count_b{0};
        std::atomic<bool> corrupt{false};
        auto check = [&](std::atomic<int>& count, uint8_t* data, int length) {
            if (length != 8 || data[0] != uint8_t(count.load()) || data[7] != 0x5A) corrupt = true;
            ++count;
        };
        first.listen(0x153, [&](uint16_t, uint8_t* data, int n) { check(count_a, data, n); });
        second.listen(0x153, [&](uint16_t, uint8_t* data, int n) { check(count_b, data, n); });
        for (int i = 0; i < 100 && (!first.ready() || !second.ready()); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        require(first.ready() && second.ready(), "bridge health reaches both clients");
        for (int i = 0; i < 64; ++i) {
            uint8_t data[8]{}; data[0] = uint8_t(i); data[7] = 0x5A;
            require((i % 2 ? first : second).transmit(0x120, data, 8) == 0, "submit command");
            for (int j = 0; j < 100 && (count_a <= i || count_b <= i); ++j)
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            require(count_a == i + 1 && count_b == i + 1, "both clients receive once");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        require(!corrupt && count_a == 64 && count_b == 64, "payload, order, no feedback loop");
        // Simulator is terminated by the test harness after this marker.
        std::cout << "READY_FOR_BRIDGE_STOP" << std::endl;
        for (int i = 0; i < 300 && first.ready(); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        require(!first.ready() && !second.ready(), "bridge loss clears ready");
        uint8_t data[8]{};
        require(first.transmit(0x120, data, 8) != 0, "offline submission rejected");
        std::cout << "socketcan_test passed" << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << std::endl;
        return 1;
    }
}

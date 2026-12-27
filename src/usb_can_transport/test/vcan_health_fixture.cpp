// Test-only health service for direct vcan input. No USB, TX queue or CAN forwarding.
#include "usb_can_transport/shared_socketcan.hpp"
#include <csignal>
#include <iostream>

namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    int fd = -1;
    try {
        const auto address = bngu_can::abstract_address(bngu_can::status_name(argv[1]));
        fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (fd < 0 || bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0)
            throw std::runtime_error("cannot bind test health service");
        bngu_can::Health health{};
        health.ready = 1;
        health.session = bngu_can::now_ns();
        std::signal(SIGTERM, stop);
        std::signal(SIGINT, stop);
        while (!stopping) {
            pollfd descriptor{fd, POLLIN, 0};
            if (poll(&descriptor, 1, 50) <= 0) continue;
            char query[8]; sockaddr_un peer{}; socklen_t size = sizeof(peer);
            const auto count = recvfrom(fd, query, sizeof(query), MSG_DONTWAIT,
                                        reinterpret_cast<sockaddr*>(&peer), &size);
            if (count != 1 || query[0] != 'H') continue;
            health.generated_at = bngu_can::now_ns();
            sendto(fd, &health, sizeof(health), MSG_DONTWAIT,
                   reinterpret_cast<sockaddr*>(&peer), size);
        }
        close(fd);
        return 0;
    } catch (const std::exception& error) {
        if (fd >= 0) close(fd);
        std::cerr << error.what() << '\n';
        return 1;
    }
}

#include "usb_can_transport/bridge_queue.hpp"
#include "usb_can_transport/bridge_device.hpp"
#include "usb_can_transport/rx_trace.hpp"

#include <csignal>
#include <linux/rtnetlink.h>
#include <iostream>
#include <sstream>
#include <vector>

namespace {
volatile std::sig_atomic_t stopping = 0;
void stop(int) { stopping = 1; }

// A physical CAN interface here could reflect USB RX back onto another bus.
// Verify kernel device kind, not the user-selected interface name.
bool is_vcan(const std::string& interface) {
    const auto index = if_nametoindex(interface.c_str());
    if (!index) return false;
    const int fd = ::socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE);
    if (fd < 0) return false;
    struct Guard { int fd; ~Guard() { ::close(fd); } } guard{fd};
    struct { nlmsghdr header; ifinfomsg info; } request{};
    request.header.nlmsg_len = NLMSG_LENGTH(sizeof(ifinfomsg));
    request.header.nlmsg_type = RTM_GETLINK;
    request.header.nlmsg_flags = NLM_F_REQUEST;
    request.header.nlmsg_seq = 1;
    request.info.ifi_family = AF_UNSPEC;
    request.info.ifi_index = static_cast<int>(index);
    sockaddr_nl kernel{}; kernel.nl_family = AF_NETLINK;
    if (sendto(fd, &request, request.header.nlmsg_len, 0,
               reinterpret_cast<sockaddr*>(&kernel), sizeof(kernel)) < 0) return false;
    pollfd descriptor{fd, POLLIN, 0};
    if (poll(&descriptor, 1, 1000) <= 0) return false;
    alignas(nlmsghdr) char buffer[8192];
    int bytes = static_cast<int>(recv(fd, buffer, sizeof(buffer), 0));
    for (auto* header = reinterpret_cast<nlmsghdr*>(buffer); NLMSG_OK(header, bytes);
         header = NLMSG_NEXT(header, bytes)) {
        if (header->nlmsg_type != RTM_NEWLINK || header->nlmsg_seq != 1 ||
            header->nlmsg_len < NLMSG_LENGTH(sizeof(ifinfomsg))) continue;
        const auto* info = reinterpret_cast<ifinfomsg*>(NLMSG_DATA(header));
        if (info->ifi_index != static_cast<int>(index)) continue;
        int size = IFLA_PAYLOAD(header);
        for (auto* attr = IFLA_RTA(info); RTA_OK(attr, size); attr = RTA_NEXT(attr, size)) {
            if ((attr->rta_type & NLA_TYPE_MASK) != IFLA_LINKINFO) continue;
            int nested_size = RTA_PAYLOAD(attr);
            for (auto* kind = reinterpret_cast<rtattr*>(RTA_DATA(attr)); RTA_OK(kind, nested_size);
                 kind = RTA_NEXT(kind, nested_size)) {
                if ((kind->rta_type & NLA_TYPE_MASK) == IFLA_INFO_KIND &&
                    RTA_PAYLOAD(kind) == 5 && std::memcmp(RTA_DATA(kind), "vcan", 5) == 0) return true;
            }
        }
    }
    return false;
}

unsigned parse_number(const std::string& text) {
    size_t end = 0;
    const auto number = std::stoul(text, &end, 0);
    if (end != text.size() || number > 0x7FF) throw std::invalid_argument("invalid ID or TTL");
    return static_cast<unsigned>(number);
}
}

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: usb_can_bridge [--card auto|usb_fdcan|usb_can_v2] vcan0 ID:latest|fifo:TTL_MS [...]\n"
                     "example: usb_can_bridge vcan0 0x120:latest:100\n"
                     "Only listed TX IDs are forwarded. RX forwards all classic standard frames.\n";
        return 2;
    }
    try {
        int first = 1;
        std::string card = "usb_fdcan";
        if (std::string(argv[first]) == "--card") {
            if (argc < 5) throw std::invalid_argument("--card requires a physical type, interface and TX rules");
            card = argv[++first];
            ++first;
        }
        if (first + 1 >= argc) throw std::invalid_argument("missing interface or TX rules");
        if (card != "usb_fdcan" && card != "usb_can_v2" && card != "auto")
            throw std::invalid_argument("physical card must be auto, usb_fdcan or usb_can_v2");
        const std::string interface = argv[first];
        std::unordered_map<uint16_t, bngu_can::Rule> rules;
        for (int i = first + 1; i < argc; ++i) {
            std::istringstream input(argv[i]);
            std::string id, policy, ttl, extra;
            if (!std::getline(input, id, ':') || !std::getline(input, policy, ':') ||
                !std::getline(input, ttl, ':') || std::getline(input, extra, ':') ||
                (policy != "latest" && policy != "fifo")) throw std::invalid_argument("invalid TX rule");
            const auto can_id = static_cast<uint16_t>(parse_number(id));
            const auto ms = parse_number(ttl);
            if (ms == 0 || !rules.emplace(can_id, bngu_can::Rule{policy == "latest", int(ms)}).second)
                throw std::invalid_argument("duplicate ID or zero TTL");
        }
        if (!is_vcan(interface)) throw std::invalid_argument("bridge requires a vcan device");
        bngu_can::RawSocket socket(interface);
        const auto address = bngu_can::abstract_address(bngu_can::status_name(interface));
        const int health_fd = ::socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        if (health_fd < 0 || bind(health_fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
            if (health_fd >= 0) ::close(health_fd);
            throw std::runtime_error("bridge already running or cannot bind health socket");
        }
        struct FdGuard { int fd; ~FdGuard() { ::close(fd); } } health_guard{health_fd};
        bngu_can::RxTrace trace;
        usb_can_transport::BridgeDevice usb(card);
        bngu_can::BridgeQueue queue;
        std::atomic<uint64_t> transmitted{0}, failed{0}, dropped{0}, received{0};
        std::thread worker;
        struct Shutdown {
            bngu_can::BridgeQueue& queue;
            std::thread& worker;
            usb_can_transport::BridgeDevice& usb;
            ~Shutdown() { queue.stop(); if (worker.joinable()) worker.join(); usb.close(); }
        } shutdown{queue, worker, usb};
        // Nonblocking send from the USB callback: no unbounded RX forwarding queue.
        usb.listen_all([&](uint16_t id, uint8_t* bytes, int length) {
            const auto callback_ns = trace.enabled() ? bngu_can::now_ns() : 0;
            can_frame frame{};
            frame.can_id = id; frame.len = static_cast<uint8_t>(length);
            if (length) std::memcpy(frame.data, bytes, length);
            const auto begin_ns = trace.enabled() ? bngu_can::now_ns() : 0;
            const auto cpu_begin = trace.enabled() ? bngu_can::thread_cpu_ns() : 0;
            const bool ok = socket.send(frame);
            const auto cpu_ns = trace.enabled() ? bngu_can::thread_cpu_ns() - cpu_begin : 0;
            const auto end_ns = trace.enabled() ? bngu_can::now_ns() : 0;
            if (ok) ++received; else ++dropped;
            if (trace.enabled()) trace.record(frame, callback_ns, begin_ns, end_ns, ok, cpu_ns);
        });
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        worker = std::thread([&] {
            bngu_can::Pending pending{};
            while (queue.pop(pending)) {
                const auto age = bngu_can::now_ns() - pending.stamp;
                if (!usb.ready() || pending.stamp < usb.session_ns() || age < 0 ||
                    age > int64_t(pending.rule.ttl_ms) * 1000000) { ++dropped; continue; }
                const auto session = usb.session_ns();
                if (pending.stamp < session) { ++dropped; continue; }
                if (usb.transmit_before(static_cast<uint16_t>(pending.frame.can_id),
                        pending.frame.data, pending.frame.len, session,
                        pending.stamp + int64_t(pending.rule.ttl_ms) * 1000000) == USB_CAN_OK) ++transmitted;
                else { ++failed; dropped += queue.clear(); }
            }
        });
        // Shutdown guard joins all threads before callback resources die.
        while (!stopping) {
            usb.tick();
            pollfd fds[2]{{socket.fd(), POLLIN, 0}, {health_fd, POLLIN, 0}};
            if (poll(fds, 2, 10) < 0) continue;
            char query[8]; sockaddr_un peer{}; socklen_t peer_size = sizeof(peer);
            const auto n = recvfrom(health_fd, query, sizeof(query), MSG_DONTWAIT,
                                    reinterpret_cast<sockaddr*>(&peer), &peer_size);
            if (n == 1 && query[0] == 'H') {
                bngu_can::Health health{};
                health.ready = usb.ready(); health.session = usb.session_ns();
                health.generated_at = bngu_can::now_ns();
                health.transmitted = transmitted; health.failed = failed;
                health.dropped = dropped; health.received = received;
                sendto(health_fd, &health, sizeof(health), MSG_DONTWAIT,
                       reinterpret_cast<sockaddr*>(&peer), peer_size);
            }
            if (!usb.ready()) dropped += queue.clear();
            for (int i = 0; i < 64; ++i) {
                can_frame frame{}; int64_t stamp = 0;
                if (!socket.receive(frame, stamp)) break;
                auto rule = rules.find(static_cast<uint16_t>(frame.can_id));
                if (rule == rules.end() || !usb.ready() || stamp < usb.session_ns() ||
                    !queue.push({frame, stamp, rule->second})) ++dropped;
            }
        }
        queue.stop();
        worker.join();
        usb.close(); // joins USB callbacks before socket and counters are destroyed
        if (!trace.save()) throw std::runtime_error("cannot save RX trace");
        std::cerr << "bridge: tx=" << transmitted << " failed=" << failed
                  << " dropped=" << dropped << " rx=" << received << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}

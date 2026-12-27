#pragma once

// Linux-only, ROS/libusb independent client shared by navigation and vision.
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <sys/syscall.h>
#include <fcntl.h>
#include <cstdlib>

#include <atomic>
#include <chrono>
#include <cstring>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace bngu_can {
using Clock = std::chrono::steady_clock;
inline int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

// Optional diagnostic marker maps namespace-local gettid() to ftrace's kernel TID.
// Called once per traced thread, never for every frame. No file is created.
inline int diagnostic_tid() {
    const auto tid = static_cast<int>(syscall(SYS_gettid));
    if (const char* path = std::getenv("BNGU_TRACE_MARKER")) {
        const int fd = open(path, O_WRONLY | O_CLOEXEC);
        if (fd < 0) throw std::runtime_error("cannot open diagnostic trace marker");
        const auto text = std::string("bngu_tid local_tid=") + std::to_string(tid) + "\n";
        const auto written = write(fd, text.data(), text.size());
        close(fd);
        if (written != static_cast<ssize_t>(text.size()))
            throw std::runtime_error("cannot write diagnostic trace marker");
    }
    return tid;
}

inline std::string status_name(const std::string& interface) {
    if (interface.empty() || interface.size() >= IFNAMSIZ ||
        interface.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-.") != std::string::npos)
        throw std::invalid_argument("invalid CAN interface name");
    // Linux abstract socket: no stale filesystem socket to delete on restart.
    return "bngu-can-bridge-" + interface;
}

inline sockaddr_un abstract_address(const std::string& name) {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (name.size() + 1 >= sizeof(address.sun_path)) throw std::invalid_argument("socket name too long");
    std::memcpy(address.sun_path + 1, name.data(), name.size());
    return address;
}

// Same-machine binary health protocol. Entire struct is value-initialized.
struct Health {
    uint32_t magic = 0x424E4731;
    uint32_t ready = 0;
    int64_t session = 0;
    int64_t generated_at = 0;
    uint64_t transmitted = 0;
    uint64_t failed = 0;
    uint64_t dropped = 0;
    uint64_t received = 0;
};

class RawSocket {
public:
    explicit RawSocket(const std::string& interface) {
        status_name(interface);
        fd_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
        if (fd_ < 0) throw std::runtime_error("cannot create CAN socket");
        sockaddr_can address{};
        address.can_family = AF_CAN;
        address.can_ifindex = if_nametoindex(interface.c_str());
        int disabled = 0;
        if (!address.can_ifindex ||
            setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &disabled, sizeof(disabled)) < 0 ||
            bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
            ::close(fd_);
            throw std::runtime_error("cannot bind CAN interface " + interface);
        }
        // Preserve kernel enqueue time when commands wait in socket buffers.
        int enabled = 1;
        if (setsockopt(fd_, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) < 0) {
            ::close(fd_);
            throw std::runtime_error("cannot enable CAN timestamps");
        }
    }
    ~RawSocket() { ::close(fd_); }
    RawSocket(const RawSocket&) = delete;
    RawSocket& operator=(const RawSocket&) = delete;
    int fd() const { return fd_; }
    bool send(const can_frame& frame) {
        return ::write(fd_, &frame, sizeof(frame)) == sizeof(frame);
    }
    bool receive(can_frame& frame, int64_t& time_ns, int64_t* receive_end_ns = nullptr) {
        iovec iov{&frame, sizeof(frame)};
        alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))]{};
        msghdr message{};
        message.msg_iov = &iov;
        message.msg_iovlen = 1;
        message.msg_control = control;
        message.msg_controllen = sizeof(control);
        auto count = recvmsg(fd_, &message, MSG_DONTWAIT);
        if (count != sizeof(frame) || message.msg_flags & (MSG_TRUNC | MSG_CTRUNC) ||
            (frame.can_id & ~CAN_SFF_MASK) || frame.len > 8) return false;
        // SCM_TIMESTAMPNS uses CLOCK_REALTIME; convert relative to local clocks.
        time_ns = now_ns();
        if (receive_end_ns) *receive_end_ns = time_ns;
        for (auto* c = CMSG_FIRSTHDR(&message); c; c = CMSG_NXTHDR(&message, c)) {
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS &&
                c->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
                timespec stamp{};
                std::memcpy(&stamp, CMSG_DATA(c), sizeof(stamp));
                const auto real_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count();
                time_ns -= real_now - (int64_t(stamp.tv_sec) * 1000000000 + stamp.tv_nsec);
            }
        }
        return true;
    }
private:
    int fd_ = -1;
};

class Client {
public:
    using Callback = std::function<void(uint16_t, uint8_t*, int)>;
    struct ReceiveTiming {
        can_frame frame;
        int64_t kernel_ns, receive_ns, callback_begin_ns, callback_end_ns;
        int tid;
    };
    using Observer = std::function<void(const ReceiveTiming&)>;
    // Optional diagnostic observer runs after the business callback. Keep it short;
    // its work contributes to the next frame's delay. Empty in production by default.
    explicit Client(const std::string& interface, Observer observer = {})
        : raw_(interface), observer_(std::move(observer)) {
        if (setsockopt(raw_.fd(), SOL_CAN_RAW, CAN_RAW_FILTER, nullptr, 0) < 0)
            throw std::runtime_error("cannot initialize CAN filters");
        health_fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
        sockaddr_un local{};
        local.sun_family = AF_UNIX;
        // Linux autobind assigns a unique abstract address to receive replies.
        if (health_fd_ < 0 || bind(health_fd_, reinterpret_cast<sockaddr*>(&local),
                                  sizeof(sa_family_t)) < 0) {
            if (health_fd_ >= 0) ::close(health_fd_);
            throw std::runtime_error("cannot create bridge health socket");
        }
        server_ = abstract_address(status_name(interface));
        try { receiver_ = std::thread([this] { receive_loop(); }); }
        catch (...) { ::close(health_fd_); throw; }
    }
    ~Client() { close(); ::close(health_fd_); }
    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;
    bool ready() const {
        return running_ && online_ && now_ns() - last_health_.load() < 350000000;
    }
    int transmit(uint16_t id, const uint8_t* data, int length) {
        if (length < 0 || length > 8 || id > 0x7FF || (length && !data)) return -1;
        if (!ready()) return -1;
        can_frame frame{};
        frame.can_id = id;
        frame.len = static_cast<uint8_t>(length);
        if (length) std::memcpy(frame.data, data, length);
        // Success means local submission, not physical transmission/MCU execution.
        return raw_.send(frame) ? 0 : -1;
    }
    int listen(uint16_t id, Callback callback) {
        if (id > 0x7FF || !callback) return -1;
        std::lock_guard<std::mutex> lock(mutex_);
        std::vector<can_filter> filters;
        for (const auto& entry : callbacks_)
            filters.push_back({entry.first, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG});
        if (!callbacks_.count(id)) filters.push_back({id, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG});
        if (setsockopt(raw_.fd(), SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(),
                       static_cast<socklen_t>(filters.size() * sizeof(can_filter))) < 0) return -1;
        callbacks_[id] = std::move(callback);
        return 0;
    }
    void close() {
        running_ = false;
        online_ = false;
        if (receiver_.joinable()) receiver_.join();
    }
private:
    void receive_loop() {
        const auto tid = observer_ ? diagnostic_tid() : 0;
        auto next_query = Clock::now();
        while (running_) {
            if (Clock::now() >= next_query) {
                char query = 'H';
                sendto(health_fd_, &query, 1, MSG_DONTWAIT,
                       reinterpret_cast<sockaddr*>(&server_), sizeof(server_));
                next_query = Clock::now() + std::chrono::milliseconds(100);
            }
            pollfd descriptors[2]{{raw_.fd(), POLLIN, 0}, {health_fd_, POLLIN, 0}};
            if (poll(descriptors, 2, 10) < 0) continue;
            if (descriptors[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                online_ = false;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }
            Health health{};
            sockaddr_un from{};
            socklen_t from_length = sizeof(from);
            auto n = recvfrom(health_fd_, &health, sizeof(health), MSG_DONTWAIT,
                              reinterpret_cast<sockaddr*>(&from), &from_length);
            if (n == sizeof(health) && health.magic == 0x424E4731 &&
                health.generated_at <= now_ns() && now_ns() - health.generated_at < 350000000 &&
                from_length == sizeof(server_) && std::memcmp(&from, &server_, sizeof(server_)) == 0) {
                online_ = health.ready == 1;
                session_ = health.session;
                last_health_ = health.generated_at;
            }
            // Bounded batch so CAN traffic cannot starve health polling/shutdown.
            for (int i = 0; i < 64; ++i) {
                can_frame frame{};
                int64_t stamp = 0;
                int64_t receive_ns = 0;
                if (!raw_.receive(frame, stamp, observer_ ? &receive_ns : nullptr)) break;
                if (!ready() || stamp < session_ || stamp > now_ns()) continue;
                Callback callback;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    auto it = callbacks_.find(static_cast<uint16_t>(frame.can_id));
                    if (it != callbacks_.end()) callback = it->second;
                }
                if (callback) {
                    try {
                        const auto begin = observer_ ? now_ns() : 0;
                        callback(static_cast<uint16_t>(frame.can_id), frame.data, frame.len);
                        if (observer_) observer_({frame, stamp, receive_ns, begin, now_ns(), tid});
                    }
                    catch (...) { running_ = false; online_ = false; break; }
                }
            }
        }
    }
    RawSocket raw_;
    Observer observer_;
    int health_fd_ = -1;
    sockaddr_un server_{};
    std::atomic<bool> running_{true}, online_{false};
    std::atomic<int64_t> last_health_{0};
    std::thread receiver_;
    std::mutex mutex_;
    std::unordered_map<uint16_t, Callback> callbacks_;
    int64_t session_ = 0;
};
}  // namespace bngu_can

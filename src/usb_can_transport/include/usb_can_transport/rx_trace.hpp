#pragma once

#include "usb_can_transport/shared_socketcan.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sys/syscall.h>

namespace bngu_can {
// Opt-in, bounded diagnostics. One USB RX thread writes; save only after USB join.
inline std::atomic<bool> trace_usb_reads{false};
inline thread_local int64_t trace_usb_return_ns = 0;
inline int64_t thread_cpu_ns() {
    timespec time{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &time) != 0)
        throw std::runtime_error("cannot read thread CPU clock");
    return int64_t(time.tv_sec) * 1000000000 + time.tv_nsec;
}
inline void mark_usb_read() {
    if (trace_usb_reads.load(std::memory_order_relaxed)) {
        static thread_local const auto tid = diagnostic_tid();
        (void)tid;
        trace_usb_return_ns = now_ns();
    }
}

class RxTrace {
public:
    RxTrace() {
        if (const char* path = std::getenv("BNGU_CAN_TRACE")) path_ = path;
        if (!path_.empty()) {
            rows_.reserve(capacity_);
            trace_usb_reads = true;
        }
    }
    bool enabled() const { return !path_.empty(); }
    void record(const can_frame& frame, int64_t callback, int64_t begin, int64_t end, bool ok,
                int64_t cpu_ns) {
        if (rows_.size() == capacity_) { ++overflow_; return; }
        uint64_t token = 0;
        std::memcpy(&token, frame.data, frame.len);
        static thread_local const auto tid = static_cast<int>(syscall(SYS_gettid));
        rows_.push_back({token, trace_usb_return_ns, callback, begin, end, cpu_ns, frame.can_id, tid, ok});
    }
    bool save() {
        if (!enabled()) return true;
        trace_usb_reads = false;
        std::ofstream out(path_);
        out << "token,id,usb_return_ns,bridge_callback_ns,write_begin_ns,write_end_ns,ok,write_cpu_ns,tid\n";
        for (const auto& r : rows_)
            out << r.token << ',' << r.id << ',' << r.usb << ',' << r.callback << ','
                << r.begin << ',' << r.end << ',' << r.ok << ',' << r.cpu << ',' << r.tid << '\n';
        std::cerr << "RX trace: rows=" << rows_.size() << " overflow=" << overflow_ << '\n';
        return out.good();
    }
private:
    struct Row { uint64_t token; int64_t usb, callback, begin, end, cpu; uint32_t id; int tid; bool ok; };
    static constexpr size_t capacity_ = 100000;
    std::string path_;
    std::vector<Row> rows_;
    uint64_t overflow_ = 0;
};
}  // namespace bngu_can

#pragma once

#include "usb_can_transport/shared_socketcan.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>

namespace bngu_can {
// Opt-in, bounded diagnostics. One USB RX thread writes; save only after USB join.
inline std::atomic<bool> trace_usb_reads{false};
inline thread_local int64_t trace_usb_return_ns = 0;
inline void mark_usb_read() {
    if (trace_usb_reads.load(std::memory_order_relaxed)) trace_usb_return_ns = now_ns();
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
    void record(const can_frame& frame, int64_t callback, int64_t begin, int64_t end, bool ok) {
        if (rows_.size() == capacity_) { ++overflow_; return; }
        uint64_t token = 0;
        std::memcpy(&token, frame.data, frame.len);
        rows_.push_back({token, trace_usb_return_ns, callback, begin, end, frame.can_id, ok});
    }
    bool save() {
        if (!enabled()) return true;
        trace_usb_reads = false;
        std::ofstream out(path_);
        out << "token,id,usb_return_ns,bridge_callback_ns,write_begin_ns,write_end_ns,ok\n";
        for (const auto& r : rows_)
            out << r.token << ',' << r.id << ',' << r.usb << ',' << r.callback << ','
                << r.begin << ',' << r.end << ',' << r.ok << '\n';
        std::cerr << "RX trace: rows=" << rows_.size() << " overflow=" << overflow_ << '\n';
        return out.good();
    }
private:
    struct Row { uint64_t token; int64_t usb, callback, begin, end; uint32_t id; bool ok; };
    static constexpr size_t capacity_ = 100000;
    std::string path_;
    std::vector<Row> rows_;
    uint64_t overflow_ = 0;
};
}  // namespace bngu_can

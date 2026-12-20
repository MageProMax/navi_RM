#pragma once
#include "usb_can_transport/shared_socketcan.hpp"
#include <condition_variable>
#include <deque>

namespace bngu_can {
struct Rule { bool latest; int ttl_ms; };
struct Pending { can_frame frame; int64_t stamp; Rule rule; };
// All methods own mutex_; replacement applies only to explicitly configured IDs.
class BridgeQueue {
public:
    bool push(Pending item) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) return false;
        if (item.rule.latest) {
            for (auto it = queue_.begin(); it != queue_.end(); ++it) {
                if (it->frame.can_id == item.frame.can_id) {
                    queue_.erase(it); // move latest value to tail: avoid starvation
                    break;
                }
            }
        }
        if (queue_.size() >= 64) return false;
        queue_.push_back(item);
        changed_.notify_one();
        return true;
    }
    bool pop(Pending& item) {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [this] { return stopped_ || !queue_.empty(); });
        if (stopped_) return false;
        item = queue_.front(); queue_.pop_front();
        return true;
    }
    size_t clear() {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto size = queue_.size(); queue_.clear(); return size;
    }
    void stop() {
        std::lock_guard<std::mutex> lock(mutex_);
        stopped_ = true; queue_.clear(); changed_.notify_all();
    }
private:
    std::mutex mutex_;
    std::condition_variable changed_;
    std::deque<Pending> queue_;
    bool stopped_ = false;
};
}  // namespace bngu_can

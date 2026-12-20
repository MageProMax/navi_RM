// Two real production Clients. Synthetic echo ID 0x120 -> 0x153 only.
#include "usb_can_transport/shared_socketcan.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>
#include <memory>
#include <sys/resource.h>

int main(int argc, char** argv) {
    if (argc != 8) {
        std::cerr << "usage: latency_probe IFACE COUNT HZ CPU_WORKERS CALLBACK_US CSV_PREFIX RUN_LABEL\n";
        return 2;
    }
    try {
        const int count = std::stoi(argv[2]), hz = std::stoi(argv[3]);
        const int workers = std::stoi(argv[4]), callback_us = std::stoi(argv[5]);
        if (count < 1 || count > 100000 || hz < 1 || hz > 10000 || workers < 0 ||
            workers > 128 || callback_us < 0 || callback_us > 100000)
            throw std::invalid_argument("invalid workload bounds");
        const std::string prefix = argv[6];
        // argv[7] is a run label, recorded for reproducible reports.
        std::vector<bngu_can::Client::ReceiveTiming> rows[2];
        std::atomic<int> received[2]{};
        std::atomic<bool> running{true};
        std::vector<std::thread> load;
        struct Join {
            std::atomic<bool>& running; std::vector<std::thread>& threads;
            ~Join() { running = false; for (auto& t : threads) if (t.joinable()) t.join(); }
        } join{running, load};
        for (int i = 0; i < workers; ++i) load.emplace_back([&] {
            volatile uint64_t value = 1;
            while (running.load(std::memory_order_relaxed))
                for (int j = 0; j < 4096; ++j) value = value * 6364136223846793005ULL + 1;
        });
        std::unique_ptr<bngu_can::Client> clients[2];
        for (int k = 0; k < 2; ++k) {
            rows[k].reserve(count + 1024);
            clients[k] = std::make_unique<bngu_can::Client>(argv[1], [&, k](const auto& row) {
                if (rows[k].size() < size_t(count + 1024)) rows[k].push_back(row);
                ++received[k];
            });
            clients[k]->listen(0x153, [&, k](uint16_t, uint8_t*, int) {
                // Deliberately slow one consumer to isolate callback-induced tails.
                if (k == 0 && callback_us) {
                    const auto until = bngu_can::now_ns() + int64_t(callback_us) * 1000;
                    while (bngu_can::now_ns() < until) {}
                }
            });
        }
        const auto ready_until = bngu_can::now_ns() + 3000000000LL;
        while ((!clients[0]->ready() || !clients[1]->ready()) && bngu_can::now_ns() < ready_until)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (!clients[0]->ready() || !clients[1]->ready()) throw std::runtime_error("bridge not ready");
        struct Sent { int64_t token, planned, end; int result; };
        std::vector<Sent> sent; sent.reserve(count);
        auto planned = bngu_can::now_ns();
        for (int i = 0; i < count; ++i) {
            std::this_thread::sleep_until(bngu_can::Clock::time_point(std::chrono::nanoseconds(planned)));
            const auto token = bngu_can::now_ns();
            uint8_t bytes[8]; std::memcpy(bytes, &token, 8);
            const int result = clients[i % 2]->transmit(0x120, bytes, 8);
            sent.push_back({token, planned, bngu_can::now_ns(), result});
            planned += 1000000000LL / hz;
        }
        const auto drain_until = bngu_can::now_ns() + 3000000000LL;
        while ((received[0] < count || received[1] < count) && bngu_can::now_ns() < drain_until)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        for (auto& client : clients) client->close();
        running = false;
        for (auto& thread : load) thread.join();
        std::ofstream tx(prefix + "-sent.csv");
        tx << "token,planned_ns,submit_end_ns,result\n";
        for (const auto& s : sent) tx << s.token << ',' << s.planned << ',' << s.end << ',' << s.result << '\n';
        std::ofstream rx(prefix + "-clients.csv");
        rx << "client,token,id,len,kernel_ns,receive_ns,callback_begin_ns,callback_end_ns\n";
        for (int k = 0; k < 2; ++k) for (const auto& r : rows[k]) {
            uint64_t token = 0; std::memcpy(&token, r.frame.data, r.frame.len);
            rx << k << ',' << token << ',' << r.frame.can_id << ',' << int(r.frame.len) << ','
               << r.kernel_ns << ',' << r.receive_ns << ',' << r.callback_begin_ns << ','
               << r.callback_end_ns << '\n';
        }
        if (!tx.good() || !rx.good()) throw std::runtime_error("cannot save probe CSV");
        rusage usage{}; getrusage(RUSAGE_SELF, &usage);
        std::cout << "run=" << argv[7] << " sent=" << sent.size() << " clients=" << received[0]
                  << ',' << received[1] << " cpu_user_s=" << usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6
                  << " cpu_system_s=" << usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6 << '\n';
        return 0;
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

#pragma once
#include <atomic>
#include <cstdint>
namespace gattserver {
// Shared policy; backend owns the delayed worker and the stack start operation.
class AdvertisingRetry {
public:
    template<class Start, class Schedule>
    int run(bool allowed, bool connected, Start start, Schedule schedule) noexcept {
        if (!allowed || connected) return 0;
        const int result = start();
        if (result == 0) {
            delay.store(100);
        } else {
            const auto current = delay.load();
            delay.store(current < 1000 ? current * 2 : 2000);
            schedule(current);
        }
        return result;
    }
private:
    std::atomic<uint32_t> delay{100};
};
}

#include "gattserver_advertising_retry.hpp"
#include <cassert>
#include <vector>
int main() {
    gattserver::AdvertisingRetry retry;
    int attempts = 0, error = -12; // Zephyr ENOMEM before connection recycling.
    std::vector<unsigned> delays;
    auto start = [&] { ++attempts; return error; };
    auto schedule = [&](unsigned ms) { delays.push_back(ms); };
    assert(retry.run(false, false, start, schedule) == 0);
    assert(retry.run(true, true, start, schedule) == 0);
    assert(attempts == 0 && delays.empty());
    for (int i = 0; i < 7; ++i) assert(retry.run(true, false, start, schedule) == -12);
    assert((delays == std::vector<unsigned>{100,200,400,800,1600,2000,2000}));
    // The recycled callback wakes the same worker; capacity is now available.
    error = 0;
    assert(retry.run(true, false, start, schedule) == 0);
    assert(attempts == 8 && delays.size() == 7);
    error = -5;
    assert(retry.run(true, false, start, schedule) == -5);
    assert(delays.back() == 100);
    // Pending retries cannot advertise during reset or an active link.
    assert(retry.run(false, false, start, schedule) == 0);
    assert(retry.run(true, true, start, schedule) == 0);
    assert(attempts == 9 && delays.size() == 8);
}

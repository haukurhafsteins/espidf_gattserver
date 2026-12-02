#pragma once
#include <atomic>
#include <cstdint>
#include <limits>
namespace gattserver {
inline void saturatingIncrement(std::atomic<uint32_t>& counter) noexcept {
    auto value = counter.load();
    while (value != std::numeric_limits<uint32_t>::max() &&
           !counter.compare_exchange_weak(value, value + 1)) {}
}
enum class ResetStep { pending, success, failure };
// One backend worker owns step(); request() may run in the ATT receive thread.
// No store mutation in that thread, and no advertising after a failed reset.
class BondReset {
public:
    bool request() noexcept {
        auto expected = Phase::idle;
        if (!phase.compare_exchange_strong(expected, Phase::queued)) {
            expected = Phase::failed;
            return phase.compare_exchange_strong(expected, Phase::queued);
        }
        return true;
    }
    void queueFailed() noexcept { (void)fail(); }
    bool advertisingAllowed() const noexcept { return phase.load() == Phase::idle; }
    uint32_t successes() const noexcept { return succeeded.load(); }
    uint32_t failures() const noexcept { return failed.load(); }
    template<class Driver> ResetStep step(Driver& driver) noexcept {
        if (phase.load() == Phase::queued) {
            polls = 0;
            if (driver.stopAdvertising() != 0) return fail();
            phase.store(Phase::disconnecting);
            if (driver.hasConnection() && driver.disconnect() != 0) return fail();
        }
        if (phase.load() != Phase::disconnecting) return ResetStep::failure;
        if (driver.hasConnection()) {
            if (++polls > 250) return fail(); // 20 ms backend ticks, five seconds
            return ResetStep::pending;
        }
        if (driver.clearBonds() != 0) return fail();
        phase.store(Phase::idle); // Permit only the post-clear advertising attempt.
        if (driver.advertise() != 0) return fail();
        saturatingIncrement(succeeded);
        return ResetStep::success;
    }
private:
    enum class Phase : uint8_t { idle, queued, disconnecting, failed };
    std::atomic<Phase> phase{Phase::idle};
    std::atomic<uint32_t> succeeded{0}, failed{0};
    unsigned polls = 0;
    ResetStep fail() noexcept {
        phase.store(Phase::failed);
        saturatingIncrement(failed);
        return ResetStep::failure;
    }
};
}

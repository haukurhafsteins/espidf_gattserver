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
// No store mutation in that thread. Failure restores connectability, even when
// only part of the store was cleared; it never reports a successful reset.
class BondReset {
public:
    bool request() noexcept {
        auto expected = Phase::idle;
        return phase.compare_exchange_strong(expected, Phase::queued);
    }
    template<class Driver> void queueFailed(Driver& driver) noexcept { (void)fail(driver); }
    bool advertisingAllowed() const noexcept { return phase.load() == Phase::idle; }
    uint32_t successes() const noexcept { return succeeded.load(); }
    uint32_t failures() const noexcept { return failed.load(); }
    template<class Driver> ResetStep step(Driver& driver) noexcept {
        if (phase.load() == Phase::queued) {
            polls = 0;
            if (driver.stopAdvertising() != 0) return fail(driver);
            phase.store(Phase::disconnecting);
            if (driver.hasConnection() && driver.disconnect() != 0) return fail(driver);
        }
        if (phase.load() != Phase::disconnecting) return ResetStep::failure;
        if (driver.hasConnection()) {
            if (++polls > 250) return fail(driver); // 20 ms backend ticks, five seconds
            return ResetStep::pending;
        }
        if (driver.clearBonds() != 0) return fail(driver);
        phase.store(Phase::idle); // Permit only the post-clear advertising attempt.
        if (driver.advertise() != 0) {
            // advertise() already queued its retry; do not count this as success.
            saturatingIncrement(failed);
            return ResetStep::failure;
        }
        saturatingIncrement(succeeded);
        return ResetStep::success;
    }
private:
    enum class Phase : uint8_t { idle, queued, disconnecting };
    std::atomic<Phase> phase{Phase::idle};
    std::atomic<uint32_t> succeeded{0}, failed{0};
    unsigned polls = 0;
    template<class Driver> ResetStep fail(Driver& driver) noexcept {
        saturatingIncrement(failed);
        phase.store(Phase::idle);
        // Backend skips an active link and retries transient start failures.
        // If disconnect timed out, its later callback can advertise normally.
        (void)driver.advertise();
        return ResetStep::failure;
    }
};
}

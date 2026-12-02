#include "gattserver_bond_reset.hpp"
#include <cassert>
#include <vector>
struct Driver {
    bool connected = true;
    int fail = 0;
    std::vector<int> calls;
    int stopAdvertising() { calls.push_back(1); return fail == 1 ? -1 : 0; }
    bool hasConnection() { return connected; }
    int disconnect() { calls.push_back(2); return fail == 2 ? -1 : 0; }
    int clearBonds() { calls.push_back(3); return fail == 3 ? -1 : 0; }
    int advertise() { calls.push_back(4); return fail == 4 ? -1 : 0; }
};
int main() {
    using gattserver::BondReset;
    using gattserver::ResetStep;
    std::atomic<uint32_t> counter{UINT32_MAX - 1};
    gattserver::saturatingIncrement(counter);
    gattserver::saturatingIncrement(counter);
    assert(counter.load() == UINT32_MAX);
    BondReset unscheduled;
    assert(unscheduled.request()); unscheduled.queueFailed();
    assert(!unscheduled.advertisingAllowed() && unscheduled.failures() == 1);
    BondReset reset;
    Driver driver;
    assert(reset.advertisingAllowed());
    assert(reset.request());
    assert(!reset.request());
    assert(!reset.advertisingAllowed());
    assert(reset.step(driver) == ResetStep::pending);
    assert((driver.calls == std::vector<int>{1,2}));
    assert(reset.step(driver) == ResetStep::pending);
    driver.connected = false;
    assert(reset.step(driver) == ResetStep::success);
    assert((driver.calls == std::vector<int>{1,2,3,4}));
    assert(reset.advertisingAllowed());
    assert(reset.successes() == 1);
    assert(reset.request());
    assert(reset.step(driver) == ResetStep::success);
    assert(reset.successes() == 2);
    for (int failure : {1,2,3,4}) {
        BondReset failed;
        Driver bad; bad.fail = failure;
        assert(failed.request());
        if (failure >= 3) { assert(failed.step(bad) == ResetStep::pending); bad.connected = false; }
        assert(failed.step(bad) == ResetStep::failure);
        assert(!failed.advertisingAllowed());
        assert(failed.failures() == 1);
        assert(failed.successes() == 0);
        if (failure < 4) for (auto call : bad.calls) assert(call != 4);
    }
    BondReset timeout;
    Driver held;
    assert(timeout.request());
    for (int i = 0; i < 250; ++i) assert(timeout.step(held) == ResetStep::pending);
    assert(timeout.step(held) == ResetStep::failure);
    assert(!timeout.advertisingAllowed());
    for (auto call : held.calls) assert(call != 3 && call != 4);
}

#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include "gattserver.h"
#include "gatt_notify_log_limiter.hpp"
#include "backends/zephyr/gatt_notify_retry.hpp"

constexpr int ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_INVALID_ARG = -2;
constexpr int ESP_ERR_NO_MEM = -3, ESP_ERR_INVALID_STATE = -4;
// NimBLE's stable NOTIFY_INDICATE_ENC bit, also tested against the public API.
constexpr gatt_chr_flags_t kProtected = 0x00008000u;
constexpr uint8_t payload = 42;

namespace esp {
constexpr uint16_t BLE_HS_CONN_HANDLE_NONE = 0xffff;
constexpr int BLE_HS_ENOTCONN = 7;
struct gatt_param_t {
    gatt_chr_flags_t flags = GATT_CHR_PROP_NOTIFY | kProtected;
    bool notify_subscribed = true;
    uint16_t subscribed_conn_handle = 7, handle = 12;
    struct { struct { unsigned value = 123; } u16; } uuid;
    uint8_t stored = 0;
};
using gatt_param_handle_t = gatt_param_t *;
struct ble_gap_conn_desc { struct { bool encrypted; } sec_state; };
struct os_mbuf {};
bool connected = true, encrypted = false, lookup_fails = false;
uint16_t current_connection = 7;
int sends = 0, allocations = 0, lookups = 0;
uint16_t sent_to = BLE_HS_CONN_HANDLE_NONE;
gatt_param_handle_t change_subscription_on_lookup = nullptr;
GattNotifyLogLimiterFor<1> g_notify_log_limiter;
#define RTOS_LOGW(...) ((void)0)
int ble_gap_conn_find(uint16_t target, ble_gap_conn_desc *description) {
    ++lookups;
    if (!connected || lookup_fails || target != current_connection) return BLE_HS_ENOTCONN;
    description->sec_state.encrypted = encrypted;
    if (change_subscription_on_lookup)
        change_subscription_on_lookup->subscribed_conn_handle = 8;
    return 0;
}
esp_err_t gatt_set_value(gatt_param_handle_t handle, const void *value, size_t length) {
    if (!handle || !value || length != 1) return ESP_ERR_INVALID_ARG;
    handle->stored = *static_cast<const uint8_t *>(value);
    return ESP_OK;
}
int ble_gatts_notify(uint16_t target, uint16_t) { ++sends; sent_to = target; return 0; }
os_mbuf *ble_hs_mbuf_from_flat(const void *, uint16_t) {
    ++allocations;
    static os_mbuf buffer;
    return &buffer;
}
int ble_gatts_notify_custom(uint16_t target, uint16_t, os_mbuf *) { ++sends; sent_to = target; return 0; }
}

namespace zephyr {
constexpr int BT_SECURITY_L1 = 1, BT_SECURITY_L2 = 2, BT_GATT_CCC_NOTIFY = 1;
constexpr int K_FOREVER = -1, K_NO_WAIT = 0;
constexpr int SERIALIZED_NOTIFY_IDLE = 0, SERIALIZED_NOTIFY_WAITING = 1;
constexpr int SERIALIZED_NOTIFY_TIMED_OUT = 2, SERIALIZED_NOTIFY_TIMEOUT_MS = 250;
constexpr int K_MSEC(unsigned value) { return static_cast<int>(value); }
struct bt_conn { int security = BT_SECURITY_L1; } link;
struct bt_gatt_attr {} attribute;
struct gatt_param_t {
    gatt_chr_flags_t flags = GATT_CHR_PROP_NOTIFY | kProtected;
    bt_gatt_attr *value_attr = &attribute;
    uint8_t stored = 0;
};
using gatt_param_handle_t = gatt_param_t *;
struct bt_gatt_notify_params {
    bt_gatt_attr *attr = nullptr;
    const void *data = nullptr;
    uint16_t len = 0;
    void (*func)(bt_conn *, void *) = nullptr;
};
bool connected = true, subscribed = true, lose_security_on_lock = false;
bool transient_then_lose_security = false;
int sends = 0, references = 0, callbacks = 0;
int g_serialized_notify_mutex = 0, g_serialized_notify_complete = 0;
int g_serialized_notify_state = SERIALIZED_NOTIFY_IDLE;
void record_attempt(gatt_param_handle_t, int) { ++callbacks; }
void (*g_notify_attempt_cb)(gatt_param_handle_t, int) = record_attempt;
bt_conn *active_connection_ref() { if (!connected) return nullptr; ++references; return &link; }
void bt_conn_unref(bt_conn *) { --references; }
bool bt_gatt_is_subscribed(bt_conn *, bt_gatt_attr *, int) { return subscribed; }
int bt_conn_get_security(bt_conn *connection) { return connection->security; }
int bt_gatt_notify(bt_conn *, bt_gatt_attr *, const void *, uint16_t) {
    ++sends;
    if (transient_then_lose_security) return -ENOMEM;
    return 0;
}
void k_mutex_lock(int *, int) { if (lose_security_on_lock) link.security = BT_SECURITY_L1; }
void k_mutex_unlock(int *) {}
void k_sem_reset(int *) {}
int k_sem_take(int *, int) { return 0; }
bool atomic_cas(int *value, int before, int after) {
    if (*value != before) return false;
    *value = after;
    return true;
}
void serialized_notify_finished(bt_conn *, void *) { g_serialized_notify_state = SERIALIZED_NOTIFY_IDLE; }
int bt_gatt_notify_cb(bt_conn *connection, bt_gatt_notify_params *parameters) {
    ++sends;
    parameters->func(connection, nullptr);
    return 0;
}
void k_sleep(int) { if (transient_then_lose_security) link.security = BT_SECURITY_L1; }
esp_err_t result_to_esp(int result) { return result == 0 ? ESP_OK : ESP_FAIL; }
esp_err_t gattserver_set_value(gatt_param_handle_t handle, const void *value, size_t length) {
    if (!handle || !value || length != 1) return ESP_ERR_INVALID_ARG;
    handle->stored = *static_cast<const uint8_t *>(value);
    return ESP_OK;
}
}

#include "notification_backends.inc"

void test_esp() {
    using namespace esp;
    for (const auto send : {gatt_notify, gatt_notify_custom}) {
        esp::gatt_param_t characteristic;
        sends = allocations = lookups = 0;
        encrypted = false;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 0 && allocations == 0); // No payload allocated on denied custom send.
        encrypted = true;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 1);
        // Restored CCCD after reconnect with the SAME numeric handle is not proof.
        encrypted = false;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 1);
        // An encrypted different peer cannot authorize the subscription's target.
        encrypted = true;
        current_connection = 8;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 1);
        current_connection = 7;
        lookup_fails = true;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 1);
        lookup_fails = false;
        connected = false;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 1);
        connected = true;
        characteristic.subscribed_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 1);
        characteristic.subscribed_conn_handle = 7;
        characteristic.notify_subscribed = false;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 1);
        characteristic.notify_subscribed = true;
        characteristic.flags = GATT_CHR_PROP_NOTIFY;
        encrypted = false;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 2); // Allow-listed battery notifications remain public.
        assert(lookups > 0);
        if (send == gatt_notify_custom) assert(characteristic.stored == 0);
        else assert(characteristic.stored == payload);
        characteristic.flags |= kProtected;
        encrypted = true;
        change_subscription_on_lookup = &characteristic;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sent_to == 7); // The proof must authorize the exact send target.
        change_subscription_on_lookup = nullptr;
    }
}

void test_zephyr() {
    using namespace zephyr;
    for (const auto send : {zephyr::gattserver_notify, zephyr::gattserver_notify_custom,
                           zephyr::gattserver_notify_reliable, zephyr::gattserver_notify_serialized}) {
        zephyr::gatt_param_t characteristic;
        sends = callbacks = 0;
        link.security = BT_SECURITY_L1;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 0 && references == 0);
        link.security = BT_SECURITY_L2;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 1 && references == 0);
        connected = false;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 1 && references == 0);
        // Bond-restored subscription remains enabled on an unencrypted new link.
        connected = true;
        link.security = BT_SECURITY_L1;
        assert(send(&characteristic, &payload, 1) != ESP_OK);
        assert(sends == 1 && references == 0);
        subscribed = false;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 1 && references == 0);
        subscribed = true;
        characteristic.flags = GATT_CHR_PROP_NOTIFY;
        assert(send(&characteristic, &payload, 1) == ESP_OK);
        assert(sends == 2 && references == 0);
        if (send == zephyr::gattserver_notify_custom) assert(characteristic.stored == 0);
        else assert(characteristic.stored == payload);
    }
    zephyr::gatt_param_t characteristic;
    sends = 0;
    link.security = BT_SECURITY_L2;
    lose_security_on_lock = true;
    assert(zephyr::gattserver_notify_serialized(&characteristic, &payload, 1) == ESP_ERR_INVALID_STATE);
    assert(sends == 0 && references == 0);
    lose_security_on_lock = false;
    link.security = BT_SECURITY_L2;
    transient_then_lose_security = true;
    assert(zephyr::gattserver_notify_reliable(&characteristic, &payload, 1) == ESP_ERR_INVALID_STATE);
    assert(sends == 1 && references == 0); // Retry must recheck security.
    transient_then_lose_security = false;
}

void test_esp_readiness() {
    using namespace esp;
    esp::gatt_param_t characteristic;
    connected = true;
    encrypted = false;
    lookup_fails = false;
    current_connection = 7;
    change_subscription_on_lookup = nullptr;
    assert(!gatt_is_notify_ready(nullptr));
    assert(!gatt_is_notify_ready(&characteristic));
    characteristic.flags = GATT_CHR_PROP_NOTIFY; // Public battery needs no pairing.
    assert(gatt_is_notify_ready(&characteristic));
    characteristic.flags |= kProtected;
    encrypted = true;
    assert(gatt_is_notify_ready(&characteristic));
    characteristic.notify_subscribed = false;
    assert(!gatt_is_notify_ready(&characteristic));
    characteristic.notify_subscribed = true;
    connected = false;
    assert(!gatt_is_notify_ready(&characteristic));
    characteristic.flags = GATT_CHR_PROP_NOTIFY;
    assert(!gatt_is_notify_ready(&characteristic)); // Public still needs a live link.
    characteristic.flags |= kProtected;
    connected = true;
    encrypted = false; // Restored CCCD on a new link with the same numeric handle.
    assert(!gatt_is_notify_ready(&characteristic));
    encrypted = true;
    current_connection = 8; // Another encrypted peer must not authorize this target.
    assert(!gatt_is_notify_ready(&characteristic));
    current_connection = 7;
    lookup_fails = true;
    assert(!gatt_is_notify_ready(&characteristic));
    lookup_fails = false;
    characteristic.subscribed_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    assert(!gatt_is_notify_ready(&characteristic));
    characteristic.subscribed_conn_handle = 7;
    assert(gatt_is_notify_ready(&characteristic));
    const int sends_before = sends;
    encrypted = false; // The readiness snapshot is not a send authorization token.
    assert(gatt_notify(&characteristic, &payload, 1) == ESP_ERR_INVALID_STATE);
    assert(sends == sends_before);
}

void test_zephyr_readiness() {
    using namespace zephyr;
    zephyr::gatt_param_t characteristic;
    connected = subscribed = true;
    link.security = BT_SECURITY_L1;
    assert(!zephyr::gattserver_is_notify_ready(nullptr));
    assert(!zephyr::gattserver_is_notify_ready(&characteristic));
    characteristic.flags = GATT_CHR_PROP_NOTIFY;
    assert(zephyr::gattserver_is_notify_ready(&characteristic));
    characteristic.flags |= kProtected;
    link.security = BT_SECURITY_L2;
    assert(zephyr::gattserver_is_notify_ready(&characteristic));
    subscribed = false;
    assert(!zephyr::gattserver_is_notify_ready(&characteristic));
    subscribed = true;
    connected = false;
    assert(!zephyr::gattserver_is_notify_ready(&characteristic));
    connected = true;
    link.security = BT_SECURITY_L1;
    assert(!zephyr::gattserver_is_notify_ready(&characteristic));
    characteristic.value_attr = nullptr;
    link.security = BT_SECURITY_L2;
    assert(!zephyr::gattserver_is_notify_ready(&characteristic));
    characteristic.value_attr = &attribute;
    assert(zephyr::gattserver_is_notify_ready(&characteristic));
    const int sends_before = sends;
    link.security = BT_SECURITY_L1;
    assert(zephyr::gattserver_notify(&characteristic, &payload, 1) == ESP_ERR_INVALID_STATE);
    assert(sends == sends_before);
    assert(references == 0);
}

int main(int argc, char **argv) {
    if (argc == 1 || std::strcmp(argv[1], "esp") == 0) { test_esp(); test_esp_readiness(); }
    if (argc == 1 || std::strcmp(argv[1], "zephyr") == 0) { test_zephyr(); test_zephyr_readiness(); }
}

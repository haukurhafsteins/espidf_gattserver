#include "esp_log.h"
#if defined(CONFIG_BT_NIMBLE_ENABLED)

#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_att.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "os/os_mbuf.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "services/ans/ble_svc_ans.h"
#include <string.h>

#include "gattserver_priv.h"
#include "gattserver.h"

#define TAG "GATTServer"
#define GATT_MAX_PARAMS 60

static gatt_notify_attempt_cb_t g_notify_attempt_cb = nullptr;

// The public API is stack-neutral (gatt_uuid_t, GATT_CHR_PROP_*); NimBLE
// types exist only behind this boundary. Convert here.
static ble_uuid_any_t to_ble_uuid(const gatt_uuid_t &u)
{
    ble_uuid_any_t b = {};
    if (u.type == GATT_UUID_TYPE_16)
    {
        b.u16.u.type = BLE_UUID_TYPE_16;
        b.u16.value = u.value.u16;
    }
    else
    {
        b.u128.u.type = BLE_UUID_TYPE_128;
        memcpy(b.u128.value, u.value.u128, sizeof(b.u128.value));
    }
    return b;
}

// The neutral property flags are the Bluetooth spec bit values and are passed
// through unconverted - prove they match NimBLE's constants.
static_assert(GATT_CHR_PROP_BROADCAST == BLE_GATT_CHR_PROP_BROADCAST);
static_assert(GATT_CHR_PROP_READ == BLE_GATT_CHR_PROP_READ);
static_assert(GATT_CHR_PROP_WRITE_NO_RSP == BLE_GATT_CHR_PROP_WRITE_NO_RSP);
static_assert(GATT_CHR_PROP_WRITE == BLE_GATT_CHR_PROP_WRITE);
static_assert(GATT_CHR_PROP_NOTIFY == BLE_GATT_CHR_PROP_NOTIFY);
static_assert(GATT_CHR_PROP_INDICATE == BLE_GATT_CHR_PROP_INDICATE);
static_assert(GATT_CHR_F_READ_ENC == BLE_GATT_CHR_F_READ_ENC);
static_assert(GATT_CHR_F_WRITE_ENC == BLE_GATT_CHR_F_WRITE_ENC);
static_assert(GATT_CHR_F_NOTIFY_INDICATE_ENC == BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC);
static_assert(sizeof(gatt_chr_flags_t) == sizeof(ble_gatt_chr_flags));
static_assert(GATT_WRITE_OK == 0);
static_assert(GATT_WRITE_ERR_UNLIKELY == BLE_ATT_ERR_UNLIKELY);
static_assert(GATT_WRITE_ERR_INSUFFICIENT_RESOURCES == BLE_ATT_ERR_INSUFFICIENT_RES);

extern "C" void ble_store_config_init(void);

typedef gatt_service_t* gatt_service_handle_t;

void bleprph_host_task(void *param)
{
    ESP_LOGI(TAG, "BLE Host Task Started");
    /* This function will return only when nimble_port_stop() is executed */
    nimble_port_run();

    nimble_port_freertos_deinit();
}

static void bleprph_on_reset(int reason)
{
    MODLOG_DFLT(ERROR, "Resetting state; reason=%d\n", reason);
}

gatt_service_handle_t gattserver_register_service(const gatt_uuid_t uuid) 
{
    return gatt_register_service(to_ble_uuid(uuid));
}

gatt_param_handle_t gattserver_register_characteristics_to_service(
    gatt_service_handle_t service, const gatt_uuid_t uuid,
    gatt_param_type_t type, gatt_chr_flags_t flags, const void* init_value, size_t value_size)
{
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), type, flags, init_value, value_size);
}

gatt_param_handle_t gattserver_register_float_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, float init_value) {
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_FLOAT, flags, &init_value, sizeof(init_value));
}

gatt_param_handle_t gattserver_register_int8_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, int8_t init_value) {
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_UINT8, flags, &init_value, sizeof(init_value));
}

gatt_param_handle_t gattserver_register_uint8_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, uint8_t init_value) {
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_UINT8, flags, &init_value, sizeof(init_value));
}

gatt_param_handle_t gattserver_register_uint32_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, uint32_t init_value) {
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_UINT32, flags, &init_value, sizeof(init_value));
}

gatt_param_handle_t gattserver_register_bool_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, bool init_value) {
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_UINT32, flags, &init_value, sizeof(init_value));
}

gatt_param_handle_t gattserver_register_int32_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, int32_t init_value) {
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_INT32, flags, &init_value, sizeof(init_value));
}

gatt_param_handle_t gattserver_register_string_to_service(
    gatt_service_handle_t service,
    const gatt_uuid_t uuid, gatt_chr_flags_t flags, const char* init_value) {
        if (init_value == NULL) { ESP_LOGE(TAG, "String value is NULL"); return NULL; }
    return gatt_register_characteristics_to_service(service, to_ble_uuid(uuid), GATT_PARAM_TYPE_STRING, flags, init_value, strlen(init_value)+1);
}

esp_err_t gattserver_register_write_cb(gatt_param_handle_t handle, gatt_write_cb_t cb) 
{
    return gatt_register_write_cb(handle, cb);
}

esp_err_t gattserver_register_write_status_cb(
    gatt_param_handle_t handle, gatt_write_status_cb_t cb)
{
    return gatt_register_write_status_cb(handle, cb);
}

esp_err_t gattserver_register_read_cb(gatt_param_handle_t handle, gatt_read_cb_t cb)
{
    return gatt_register_read_cb(handle, cb);
}

void gattserver_register_disconnect_cb(gatt_disconnect_cb_t cb)
{
    extern gatt_disconnect_cb_t g_disconnect_cb;
    g_disconnect_cb = cb;
}

void gattserver_register_notify_attempt_cb(gatt_notify_attempt_cb_t cb)
{
    g_notify_attempt_cb = cb;
}

void gattserver_register_link_info_cb(gatt_link_info_cb_t)
{
    // NimBLE link telemetry is not currently consumed by ESP builds.
}

esp_err_t gattserver_notify(gatt_param_handle_t handle, const void* new_value, size_t len)
{
    const esp_err_t result = gatt_notify(handle, new_value, len);
    if (g_notify_attempt_cb != nullptr)
        g_notify_attempt_cb(handle, static_cast<int>(result));
    return result;
}

esp_err_t gattserver_notify_reliable(
    gatt_param_handle_t handle, const void *new_value, size_t len)
{
    return gattserver_notify(handle, new_value, len);
}

esp_err_t gattserver_notify_serialized(
    gatt_param_handle_t handle, const void *new_value, size_t len)
{
    return gattserver_notify(handle, new_value, len);
}

esp_err_t gattserver_notify_custom(
    gatt_param_handle_t handle, const void *value, size_t len)
{
    const esp_err_t result = gatt_notify_custom(handle, value, len);
    if (g_notify_attempt_cb != nullptr)
        g_notify_attempt_cb(handle, static_cast<int>(result));
    return result;
}

esp_err_t gattserver_set_value(
    gatt_param_handle_t handle, const void *new_value, size_t len)
{
    return gatt_set_value(handle, new_value, len);
}

bool gattserver_is_notify_subscribed(gatt_param_handle_t handle)
{
    return gatt_is_notify_subscribed(handle);
}

bool gattserver_is_notify_ready(gatt_param_handle_t handle)
{
    return gatt_is_notify_ready(handle);
}

int gattserver_get_available_notify_buffers(void)
{
    return os_msys_num_free();
}

esp_err_t gattserver_schedule_service_changed(
    uint16_t start_handle, uint16_t end_handle)
{
    return gatt_schedule_service_changed(start_handle, end_handle);
}

bool gattserver_service_changed_applied(void)
{
    return gatt_service_changed_applied();
}

esp_err_t gattserver_notify_int32(gatt_param_handle_t handle, int32_t value) { return gattserver_notify(handle, &value, sizeof(int32_t));}
esp_err_t gattserver_notify_uint32(gatt_param_handle_t handle, uint32_t value) { return gattserver_notify(handle, &value, sizeof(uint32_t));}
esp_err_t gattserver_notify_int8(gatt_param_handle_t handle, int8_t value) { return gattserver_notify(handle, &value, sizeof(int8_t));}
esp_err_t gattserver_notify_uint8(gatt_param_handle_t handle, uint8_t value) { return gattserver_notify(handle, &value, sizeof(uint8_t));}
esp_err_t gattserver_notify_bool(gatt_param_handle_t handle, bool value) { return gattserver_notify(handle, &value, sizeof(bool));}
esp_err_t gattserver_notify_float(gatt_param_handle_t handle, float value) { return gattserver_notify(handle, &value, sizeof(float));}

void gattserver_set_name(const char* name) {
    int rc = ble_svc_gap_device_name_set(name);
    if (rc != 0) {
        ESP_LOGE(TAG, "Error setting device name: %d", rc);
    } else {
        ESP_LOGI(TAG, "Device name set to: %s", name);
    }
}
void gattserver_start(const char* name) {
    /* Initialize the NimBLE host configuration. */
    ble_hs_cfg.reset_cb = bleprph_on_reset;
    ble_hs_cfg.sync_cb = gap_bleprph_on_sync;
    ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
    ble_hs_cfg.store_status_cb = gap_bond_store_status;

    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    /* Enable the appropriate bit masks to make sure the keys
     * that are needed are exchanged.
     *
     * IDENTITY (IRK) distribution is REQUIRED, not optional: phones connect
     * with resolvable private addresses that rotate (~15 min). Without the
     * peer's IRK the bond is stored under the pairing-time RPA, so after the
     * first rotation the device cannot match the phone to its stored LTK,
     * encryption fails with "key missing" and the phone drops every connect
     * until the user forgets the device (field brick, A2 band 2026-07-20).
     */
    ble_hs_cfg.sm_our_key_dist |= BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist |= BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init nimble %d ", ret);
        return;
    }
    
    gatt_svr_init();

    /* Allow a larger ATT MTU so notifications up to ~250B (RepCtx 60B, live
       signals) aren't truncated to the 23-byte default. */
    ble_att_set_preferred_mtu(256);

    gattserver_set_name(name);

    ble_store_config_init();
    gap_bond_control_init();

    nimble_port_freertos_init(bleprph_host_task);
}

void gattserver_stop() {
    gatt_svr_deinit();
    nimble_port_freertos_deinit();
    nimble_port_stop();
    nimble_port_deinit();
}

bool gattserver_synced(void) {
    return ble_hs_synced() != 0;
}
#endif // CONFIG_BT_ENABLED

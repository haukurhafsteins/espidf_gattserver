#include <stdio.h>
#if defined(CONFIG_BT_NIMBLE_ENABLED)
#include "host/ble_gap.h"
#include "host/util/util.h"

#include "services/gap/ble_svc_gap.h"

#include "gattserver_priv.h"
#include "gattserver.h"
#include "gattserver_connection_state.hpp"
#include "gattserver_bond_reset.hpp"
#include "gattserver_advertising_retry.hpp"
#include "host/ble_store.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_npl.h"

static const char *TAG = "GAP";

static gattserver::BondReset g_bond_reset;
static std::atomic<uint32_t> g_bond_evictions{0}, g_bond_deletions{0};
static ble_npl_callout g_bond_reset_work;
static ble_npl_callout g_advertising_work;
static gattserver::AdvertisingRetry g_advertising_retry;
static gatt_bond_reset_cb_t g_bond_reset_complete = nullptr;
static uint8_t own_addr_type;
uint16_t g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
gatt_disconnect_cb_t g_disconnect_cb = nullptr;
static uint8_t g_last_disconnect_reason = 0;
static GattConnectionState g_connection_state;
uint8_t gattserver_get_last_disconnect_reason(void) { return g_last_disconnect_reason; }
uint16_t gattserver_get_att_mtu(void) { return g_connection_state.mtu(); }
bool gattserver_is_link_encrypted(void) { return g_connection_state.encrypted(); }

void gattserver_set_fast_conn(bool fast)
{
    if (g_conn_handle == BLE_HS_CONN_HANDLE_NONE)
        return;
    struct ble_gap_upd_params p = {};
    if (fast)
    {
        // ~15-30 ms — high throughput for OTA, within iOS's accepted range.
        p.itvl_min = 0x000C; // 12 * 1.25 ms = 15 ms
        p.itvl_max = 0x0018; // 24 * 1.25 ms = 30 ms
        p.latency = 0;
        p.supervision_timeout = 400; // 4 s
    }
    else
    {
        // Power-saving interval (matches the default requested on connect).
        p.itvl_min = 0x0048; // 90 ms
        p.itvl_max = 0x0068; // 130 ms
        p.latency = 0;
        p.supervision_timeout = 400; // 4 s
    }
    ble_gap_update_params(g_conn_handle, &p);
}

void gap_bleprph_on_sync(void)
{
    int rc;

#if CONFIG_EXAMPLE_RANDOM_ADDR
    /* Generate a non-resolvable private address. */
    ble_app_set_addr();
#endif

    /* Make sure we have proper identity address set (public preferred) */
#if CONFIG_EXAMPLE_RANDOM_ADDR
    rc = ble_hs_util_ensure_addr(1);
#else
    rc = ble_hs_util_ensure_addr(0);
#endif
    assert(rc == 0);

    /* Figure out address to use while advertising (no privacy for now) */
    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0)
    {
        MODLOG_DFLT(ERROR, "error determining address type; rc=%d\n", rc);
        return;
    }

    /* Printing ADDR */
    uint8_t addr_val[6] = {};
    rc = ble_hs_id_copy_addr(own_addr_type, addr_val, NULL);

    MODLOG_DFLT(INFO, "Device Address: ");
    print_addr(addr_val);
    MODLOG_DFLT(INFO, "\n");
    gatt_apply_scheduled_service_change();
    /* Begin advertising. */
#if CONFIG_EXAMPLE_EXTENDED_ADV
    ext_bleprph_advertise();
#else
    gap_advertise();
#endif
}
/**
 * The nimble host executes this callback when a GAP event occurs.  The
 * application associates a GAP event callback with each connection that forms.
 * bleprph uses the same callback for all connections.
 *
 * @param event The type of event being signalled.
 * @param ctxt  Various information pertaining to the event.
 * @param arg   Application-specified argument; unused by
 *                  bleprph.
 *
 * @return      0 if the application successfully handled the
 *                  event; nonzero on failure.  The semantics
 *                  of the return code is specific to the
 *                  particular GAP event being signalled.
 */
int gap_bleprph_event_cb(struct ble_gap_event *event, void *arg)
{
    struct ble_gap_conn_desc desc;
    int rc;

    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0)
        {
            g_conn_handle = event->connect.conn_handle;
#ifdef USE_LIGHTSLEEP
            struct ble_gap_upd_params conn_params = {};
            conn_params.itvl_min = 0x0048;
            conn_params.itvl_max = 0x0068;
            conn_params.latency = 0;
            conn_params.supervision_timeout = 400; // 4 seconds
            ble_gap_update_params(event->connect.conn_handle, &conn_params);
#endif
        }
        else
        {
            g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            g_connection_state.reset();
        }
        /* A new connection was established or a connection attempt failed. */
        MODLOG_DFLT(INFO, "connection %s; status=%d ",
                    event->connect.status == 0 ? "established" : "failed",
                    event->connect.status);
        if (event->connect.status == 0)
        {
            rc = ble_gap_conn_find(event->connect.conn_handle, &desc);
            assert(rc == 0);
            g_connection_state.connected(
                event->connect.conn_handle,
                desc.sec_state.encrypted != 0);
            bleprph_print_conn_desc(&desc);
        }
        MODLOG_DFLT(INFO, "\n");

        if (event->connect.status != 0)
        {
            /* Connection failed; resume advertising. */
#if CONFIG_EXAMPLE_EXTENDED_ADV
            ext_bleprph_advertise();
#else
            gap_advertise();
#endif
        }

#if MYNEWT_VAL(BLE_POWER_CONTROL)
        bleprph_power_control(event->connect.conn_handle);
#endif
        // rc = ble_gap_security_initiate(event->connect.conn_handle);
        // ESP_LOGI(TAG, "ble_gap_security_initiate rc=%d", rc);
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        gatt_clear_subscription_state(event->disconnect.conn.conn_handle);
        g_connection_state.disconnected(event->disconnect.conn.conn_handle);
        g_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        g_last_disconnect_reason = event->disconnect.reason;
        if (g_disconnect_cb) g_disconnect_cb(); // e.g. firmware turns the LED off
        MODLOG_DFLT(INFO, "disconnect; reason=%d ", event->disconnect.reason);
        bleprph_print_conn_desc(&event->disconnect.conn);
        MODLOG_DFLT(INFO, "\n");

        /* Connection terminated; resume advertising. */
#if CONFIG_EXAMPLE_EXTENDED_ADV
        ext_bleprph_advertise();
#else
        gap_advertise();
#endif
        break;

    case BLE_GAP_EVENT_CONN_UPDATE:
        /* The central has updated the connection parameters. */
        MODLOG_DFLT(INFO, "connection updated; status=%d ",
                    event->conn_update.status);
        rc = ble_gap_conn_find(event->conn_update.conn_handle, &desc);
        assert(rc == 0);
        bleprph_print_conn_desc(&desc);
        MODLOG_DFLT(INFO, "\n");
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        MODLOG_DFLT(INFO, "advertise complete; reason=%d",
                    event->adv_complete.reason);
#if CONFIG_EXAMPLE_EXTENDED_ADV
        ext_bleprph_advertise();
#else
        gap_advertise();
#endif
        break;

    case BLE_GAP_EVENT_ENC_CHANGE:
        /* Encryption has been enabled or disabled for this connection. */
        MODLOG_DFLT(INFO, "encryption change event; status=%d ",
                    event->enc_change.status);
        rc = ble_gap_conn_find(event->enc_change.conn_handle, &desc);
        assert(rc == 0);
        g_connection_state.encryptionChanged(
            event->enc_change.conn_handle,
            event->enc_change.status == 0 && desc.sec_state.encrypted != 0);
        bleprph_print_conn_desc(&desc);
        MODLOG_DFLT(INFO, "\n");
        break;

    case BLE_GAP_EVENT_NOTIFY_TX:
        // MODLOG_DFLT(INFO, "notify_tx event; conn_handle=%d attr_handle=%d "
        //                   "status=%d is_indication=%d",
        //             event->notify_tx.conn_handle,
        //             event->notify_tx.attr_handle,
        //             event->notify_tx.status,
        //             event->notify_tx.indication);
        break;

    case BLE_GAP_EVENT_SUBSCRIBE:
        gatt_update_subscription_state(
            event->subscribe.conn_handle,
            event->subscribe.attr_handle,
            event->subscribe.cur_notify != 0,
            event->subscribe.cur_indicate != 0);
        // MODLOG_DFLT(INFO, "subscribe event; conn_handle=%d attr_handle=%d "
        //                   "reason=%d prevn=%d curn=%d previ=%d curi=%d\n",
        //             event->subscribe.conn_handle,
        //             event->subscribe.attr_handle,
        //             event->subscribe.reason,
        //             event->subscribe.prev_notify,
        //             event->subscribe.cur_notify,
        //             event->subscribe.prev_indicate,
        //             event->subscribe.cur_indicate);
        break;

    case BLE_GAP_EVENT_MTU:
        g_connection_state.mtuChanged(
            event->mtu.conn_handle,
            event->mtu.value);
        MODLOG_DFLT(INFO, "mtu update event; conn_handle=%d cid=%d mtu=%d\n",
                    event->mtu.conn_handle,
                    event->mtu.channel_id,
                    event->mtu.value);
        break;

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        /* We already have a bond with the peer, but it is attempting to
         * establish a new secure link.  This app sacrifices security for
         * convenience: just throw away the old bond and accept the new link.
         */

        /* Delete the old bond. */
        rc = ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc);
        assert(rc == 0);
        int before = 0, after = 0;
        (void)ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &before);
        rc = ble_store_util_delete_peer(&desc.peer_id_addr);
        (void)ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &after);
        if (rc == 0 && after < before) gattserver::saturatingIncrement(g_bond_deletions);

        /* Return BLE_GAP_REPEAT_PAIRING_RETRY to indicate that the host should
         * continue with the pairing operation.
         */
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    case BLE_GAP_EVENT_PASSKEY_ACTION:
        ESP_LOGI(TAG, "PASSKEY_ACTION_EVENT started");
        struct ble_sm_io pkey = {};

        if (event->passkey.params.action == BLE_SM_IOACT_DISP)
        {
            pkey.action = event->passkey.params.action;
            pkey.passkey = 123456; // This is the passkey to be entered on peer
            ESP_LOGI(TAG, "Enter passkey %" PRIu32 "on the peer side", pkey.passkey);
            rc = ble_sm_inject_io(event->passkey.conn_handle, &pkey);
            ESP_LOGI(TAG, "ble_sm_inject_io result: %d", rc);
        }
        else if (event->passkey.params.action == BLE_SM_IOACT_NUMCMP)
        {
            ESP_LOGI(TAG, "Passkey on device's display: %" PRIu32, event->passkey.params.numcmp);
            ESP_LOGI(TAG, "Accept or reject the passkey through console in this format -> key Y or key N");
            pkey.action = event->passkey.params.action;
            // if (scli_receive_key(&key)) {
            //     pkey.numcmp_accept = key;
            // } else {
            //     pkey.numcmp_accept = 0;
            //     ESP_LOGE(TAG, "Timeout! Rejecting the key");
            // }
            rc = ble_sm_inject_io(event->passkey.conn_handle, &pkey);
            ESP_LOGI(TAG, "ble_sm_inject_io result: %d", rc);
        }
        else if (event->passkey.params.action == BLE_SM_IOACT_OOB)
        {
            static uint8_t tem_oob[16] = {};
            pkey.action = event->passkey.params.action;
            for (int i = 0; i < 16; i++)
            {
                pkey.oob[i] = tem_oob[i];
            }
            rc = ble_sm_inject_io(event->passkey.conn_handle, &pkey);
            ESP_LOGI(TAG, "ble_sm_inject_io result: %d", rc);
        }
        else if (event->passkey.params.action == BLE_SM_IOACT_INPUT)
        {
            ESP_LOGI(TAG, "Enter the passkey through console in this format-> key 123456");
            pkey.action = event->passkey.params.action;
            // if (scli_receive_key(&key)) {
            //     pkey.passkey = key;
            // } else {
            //     pkey.passkey = 0;
            //     ESP_LOGE(TAG, "Timeout! Passing 0 as the key");
            // }
            rc = ble_sm_inject_io(event->passkey.conn_handle, &pkey);
            ESP_LOGI(TAG, "ble_sm_inject_io result: %d", rc);
        }
        break;

        // case BLE_GAP_EVENT_AUTHORIZE:
        //     MODLOG_DFLT(INFO, "authorize event: conn_handle=%d attr_handle=%d is_read=%d",
        //                 event->authorize.conn_handle,
        //                 event->authorize.attr_handle,
        //                 event->authorize.is_read);

        //     /* The default behaviour for the event is to reject authorize request */
        //     event->authorize.out_response = BLE_GAP_AUTHORIZE_REJECT;
        // break;

#if MYNEWT_VAL(BLE_POWER_CONTROL)
    case BLE_GAP_EVENT_TRANSMIT_POWER:
        MODLOG_DFLT(INFO, "Transmit power event : status=%d conn_handle=%d reason=%d "
                          "phy=%d power_level=%x power_level_flag=%d delta=%d",
                    event->transmit_power.status,
                    event->transmit_power.conn_handle,
                    event->transmit_power.reason,
                    event->transmit_power.phy,
                    event->transmit_power.transmit_power_level,
                    event->transmit_power.transmit_power_level_flag,
                    event->transmit_power.delta);
        break;

    case BLE_GAP_EVENT_PATHLOSS_THRESHOLD:
        MODLOG_DFLT(INFO, "Pathloss threshold event : conn_handle=%d current path loss=%d "
                          "zone_entered =%d",
                    event->pathloss_threshold.conn_handle,
                    event->pathloss_threshold.current_path_loss,
                    event->pathloss_threshold.zone_entered);
        break;
#endif

#if MYNEWT_VAL(BLE_EATT_CHAN_NUM) > 0
    case BLE_GAP_EVENT_EATT:
        MODLOG_DFLT(INFO, "EATT %s : conn_handle=%d cid=%d",
                    event->eatt.status ? "disconnected" : "connected",
                    event->eatt.conn_handle,
                    event->eatt.cid);
        if (event->eatt.status)
        {
            /* Abort if disconnected */
            break;
        }
        cids[bearers] = event->eatt.cid;
        bearers += 1;
        if (bearers != MYNEWT_VAL(BLE_EATT_CHAN_NUM))
        {
            /* Wait until all EATT bearers are connected before proceeding */
            break;
        }
        /* Set the default bearer to use for further procedures */
        rc = ble_att_set_default_bearer_using_cid(event->eatt.conn_handle, cids[0]);
        if (rc != 0)
        {
            MODLOG_DFLT(INFO, "Cannot set default EATT bearer, rc = %d\n", rc);
            return rc;
        }

        break;
#endif

#if MYNEWT_VAL(BLE_CONN_SUBRATING)
    case BLE_GAP_EVENT_SUBRATE_CHANGE:
        MODLOG_DFLT(INFO, "Subrate change event : conn_handle=%d status=%d factor=%d",
                    event->subrate_change.conn_handle,
                    event->subrate_change.status,
                    event->subrate_change.subrate_factor);
        break;
#endif
    }

    return 0;
}

// void gap_advertise(void)
// {
//     struct ble_hs_adv_fields f = {};
//     struct ble_hs_adv_fields rsp = {};

//     // GAP name (keep it short to save space)
//     const char *name = ble_svc_gap_device_name();
//     rsp.name = (uint8_t*)name;
//     rsp.name_len = strlen(name);
//     rsp.name_is_complete = 1;

//     // Put the 128-bit service UUID in the scan response (or in 'f' if you have space there)
//     rsp.uuids128 = gatt_get_primary_service_uuid();
//     rsp.num_uuids128 = 1;
//     rsp.uuids128_is_complete = 1;

//     // Optional: include battery service (standard 16-bit) in the main ADV
//     // uint16_t batt_uuid = BLE_UUID16(BLE_GATT_SVC_BATTERY_SERVICE);
//     // f.uuids16 = (ble_uuid16_t*)&batt_uuid;
//     // f.num_uuids16 = 1;
//     // f.uuids16_is_complete = 1;

//     int rc = ble_gap_adv_set_fields(&f);        // ADV payload
//     assert(rc == 0);
//     rc = ble_gap_adv_rsp_set_fields(&rsp);      // SCAN_RSP payload
//     assert(rc == 0);

//     struct ble_gap_adv_params ap = {};
//     ap.conn_mode = BLE_GAP_CONN_MODE_UND;
//     ap.disc_mode = BLE_GAP_DISC_MODE_GEN; // sets LE General Discoverable flag

//     rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
//                            &ap, gap_bleprph_event_cb, NULL);
//     assert(rc == 0);
// }

static int gap_advertise_once()
{
    if (ble_gap_adv_active()) return 0;
    struct ble_hs_adv_fields fields;
    const char *name;
    int rc;

    /**
     *  Set the advertisement data included in our advertisements:
     *     o Flags (indicates advertisement type and other general info).
     *     o Advertising tx power.
     *     o Device name.
     *     o 16-bit service UUIDs (alert notifications).
     */

    memset(&fields, 0, sizeof fields);

    /* Advertise two flags:
     *     o Discoverability in forthcoming advertisement (general)
     *     o BLE-only (BR/EDR unsupported).
     */
    fields.flags = BLE_HS_ADV_F_DISC_GEN |
                   BLE_HS_ADV_F_BREDR_UNSUP;

    /* Indicate that the TX power level field should be included; have the
     * stack fill this value automatically.  This is done by assigning the
     * special value BLE_HS_ADV_TX_PWR_LVL_AUTO.
     */
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

    // Fixed overhead: flags(3) + tx power(3) + uuid16(4) + name header(2)
    // leaves 19 bytes of the 31-byte legacy ADV PDU for the name itself.
    constexpr size_t ADV_NAME_MAX = 19;

    name = ble_svc_gap_device_name();
    size_t name_len = strlen(name);
    fields.name = (uint8_t *)name;
    fields.name_len = name_len <= ADV_NAME_MAX ? name_len : ADV_NAME_MAX;
    fields.name_is_complete = name_len <= ADV_NAME_MAX;

    // Static storage: a GNU compound literal here is a temporary in C++, so
    // the previous code handed ble_gap_adv_set_fields a dangling pointer
    // that only worked because the dead stack slot wasn't reused yet.
    const ble_uuid_any_t *primary = gatt_get_primary_service_uuid();
    static ble_uuid16_t adv_uuid16 = BLE_UUID16_INIT(0);
    adv_uuid16.value = primary->u16.value;
    fields.uuids16 = &adv_uuid16;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        // NEVER give up on advertising: an unadvertisable payload (e.g. an
        // overlong name that slipped into NVS before length validation
        // existed) used to leave the device unreachable until reflash.
        // Retry with the name dropped entirely — a nameless device that
        // connects beats a named one that doesn't.
        MODLOG_DFLT(ERROR, "error setting advertisement data; rc=%d, retrying without name\n", rc);
        fields.name = NULL;
        fields.name_len = 0;
        fields.name_is_complete = 0;
        rc = ble_gap_adv_set_fields(&fields);
        if (rc != 0)
        {
            MODLOG_DFLT(ERROR, "error setting minimal advertisement data; rc=%d\n", rc);
            return rc;
        }
    }

    struct ble_gap_adv_params ap = {};
    memset(&ap, 0, sizeof ap);
    ap.conn_mode = BLE_GAP_CONN_MODE_UND;
    ap.disc_mode = BLE_GAP_DISC_MODE_GEN;
#ifdef USE_LIGHTSLEEP
    ap.itvl_min = 0x0100;
    ap.itvl_max = 0x0200;
#endif
    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER,
                           &ap, gap_bleprph_event_cb, NULL);
    if (rc != 0)
    {
        MODLOG_DFLT(ERROR, "error enabling advertisement; rc=%d\n", rc);
        return rc;
    }
    return 0;
}

int gap_advertise(void) {
    return g_advertising_retry.run(g_bond_reset.advertisingAllowed(),
        g_conn_handle != BLE_HS_CONN_HANDLE_NONE,
        [] { return gap_advertise_once(); },
        [](unsigned delay) {
            const int rc = ble_npl_callout_reset(&g_advertising_work, ble_npl_time_ms_to_ticks32(delay));
            if (rc != 0) MODLOG_DFLT(ERROR, "advertising retry scheduling failed; rc=%d\n", rc);
        });
}
static void advertising_work(ble_npl_event *) { (void)gap_advertise(); }

int gap_bond_store_status(struct ble_store_status_event *event, void *arg)
{
    int before = 0, after = 0;
    const bool counted = ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &before) == 0;
    const int rc = ble_store_util_status_rr(event, arg);
    if (counted && event->event_code == BLE_STORE_EVENT_OVERFLOW && rc == 0 &&
        ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &after) == 0) {
        for (int i = after; i < before; ++i) {
            gattserver::saturatingIncrement(g_bond_evictions);
            gattserver::saturatingIncrement(g_bond_deletions);
        }
    }
    return rc;
}

esp_err_t gattserver_bond_snapshot(gatt_bond_snapshot_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    int bonds = 0, cccds = 0;
    if (ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &bonds) != 0 ||
        ble_store_util_count(BLE_STORE_OBJ_TYPE_CCCD, &cccds) != 0) return ESP_FAIL;
    *out = {GATT_BOND_CAP_RESET | GATT_BOND_CAP_COUNT | GATT_BOND_CAP_CCCD |
                GATT_BOND_CAP_EVICTIONS | GATT_BOND_CAP_DELETIONS,
            static_cast<uint16_t>(bonds), MYNEWT_VAL(BLE_STORE_MAX_BONDS),
            static_cast<uint16_t>(cccds), MYNEWT_VAL(BLE_STORE_MAX_CCCDS),
            g_bond_evictions.load(), g_bond_deletions.load(),
            g_bond_reset.successes(), g_bond_reset.failures()};
    return ESP_OK;
}

namespace {
struct BondResetDriver {
    int stopAdvertising() {
        const int rc = ble_gap_adv_stop();
        return rc == BLE_HS_EALREADY ? 0 : rc;
    }
    bool hasConnection() { return g_conn_handle != BLE_HS_CONN_HANDLE_NONE; }
    int disconnect() {
        const int rc = ble_gap_terminate(g_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
        return rc == BLE_HS_ENOTCONN ? 0 : rc;
    }
    int clearBonds() {
        ble_addr_t peers[MYNEWT_VAL(BLE_STORE_MAX_BONDS)]{};
        int count = 0;
        int rc = ble_store_util_bonded_peers(peers, &count, MYNEWT_VAL(BLE_STORE_MAX_BONDS));
        if (rc != 0) return rc;
        for (int i = 0; i < count; ++i) {
            rc = ble_gap_unpair(&peers[i]); // Also removes resolving-list and peer CCCDs.
            if (rc != 0) return rc;
            gattserver::saturatingIncrement(g_bond_deletions);
        }
        // Remove orphan CCCDs too, preserving the local identity and other NVS data.
        union ble_store_key key{};
        key.cccd.peer_addr = {}; // BLE_ADDR_ANY without the C compound literal.
        rc = ble_store_util_delete_all(BLE_STORE_OBJ_TYPE_CCCD, &key);
        if (rc != 0) return rc;
        int bonds = 0, cccds = 0;
        if (ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &bonds) != 0 ||
            ble_store_util_count(BLE_STORE_OBJ_TYPE_CCCD, &cccds) != 0 || bonds || cccds)
            return BLE_HS_EUNKNOWN;
        return 0;
    }
    int advertise() { return gap_advertise(); }
};
void bond_reset_work(ble_npl_event *) {
    BondResetDriver driver;
    const auto result = g_bond_reset.step(driver);
    if (result == gattserver::ResetStep::pending) {
        if (ble_npl_callout_reset(&g_bond_reset_work, ble_npl_time_ms_to_ticks32(20)) == 0) return;
        g_bond_reset.queueFailed(driver);
    }
    const auto completed = g_bond_reset_complete;
    g_bond_reset_complete = nullptr;
    if (completed) completed(result == gattserver::ResetStep::success);
}
}
void gap_bond_control_init(void) {
    ble_npl_callout_init(&g_advertising_work, nimble_port_get_dflt_eventq(), advertising_work, nullptr);
    ble_npl_callout_init(&g_bond_reset_work, nimble_port_get_dflt_eventq(), bond_reset_work, nullptr);
}
esp_err_t gattserver_reset_bonds(gatt_bond_reset_cb_t completion) {
    if (!completion || !gattserver_is_link_encrypted()) return ESP_ERR_INVALID_STATE;
    if (!g_bond_reset.request()) return ESP_ERR_INVALID_STATE;
    g_bond_reset_complete = completion;
    // Delay lets the ATT write response leave the host before disconnection.
    if (ble_npl_callout_reset(&g_bond_reset_work, ble_npl_time_ms_to_ticks32(20)) == 0) return ESP_OK;
    g_bond_reset_complete = nullptr;
    BondResetDriver driver;
    g_bond_reset.queueFailed(driver);
    return ESP_FAIL;
}

#endif

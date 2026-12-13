
#include <assert.h>
#include <stdio.h>
#include <string.h>
#if defined(CONFIG_BT_NIMBLE_ENABLED)
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
extern "C" {
#include "services/bas/ble_svc_bas.h"
}
#include "services/ans/ble_svc_ans.h"
#include "rtos/Log.hpp"
#include "gattserver.h"
#include "gattserver_priv.h"
#include "gatt_notify_log_limiter.hpp"
#include "gattserver_service_change.hpp"
#include "gattserver_value_storage.hpp"

static constexpr const char* BLE = "BLE";

static const ble_uuid128_t gatt_svr_svc_uuid =
BLE_UUID128_INIT(0x2d, 0x71, 0xa2, 0x59, 0xb4, 0x58, 0xc8, 0x12,
    0x99, 0x99, 0x43, 0x95, 0x12, 0x2f, 0x46, 0x59);

/* A characteristic that can be subscribed to */
static uint8_t gatt_svr_chr_val;
static uint16_t gatt_svr_chr_val_handle;
static const ble_uuid128_t gatt_svr_chr_uuid =
BLE_UUID128_INIT(0x00, 0x00, 0x00, 0x00, 0x11, 0x11, 0x11, 0x11,
    0x22, 0x22, 0x22, 0x22, 0x33, 0x33, 0x33, 0x33);

/* A custom descriptor */
static uint8_t gatt_svr_dsc_val;
static const ble_uuid128_t gatt_svr_dsc_uuid =
BLE_UUID128_INIT(0x01, 0x01, 0x01, 0x01, 0x12, 0x12, 0x12, 0x12,
    0x23, 0x23, 0x23, 0x23, 0x34, 0x34, 0x34, 0x34);

static int gatt_svc_access(uint16_t conn_handle, uint16_t attr_handle,
    struct ble_gatt_access_ctxt* ctxt,
    void* arg);

typedef struct gatt_service_t {
    ble_uuid_any_t uuid;
    struct ble_gatt_svc_def def;
    struct ble_gatt_chr_def* characteristics;
    int char_count;
} gatt_service_t;

typedef struct gatt_param_t gatt_param_t;
typedef gatt_param_t* gatt_param_handle_t;

typedef struct gatt_param_t {
    ble_uuid_any_t uuid;
    ble_gatt_chr_flags flags;
    gatt_param_type_t type;
    uint8_t *value_buf;
    uint16_t value_len;
    uint16_t value_maxlen;
    uint16_t handle;
    gatt_write_cb_t write_cb;
    gatt_write_status_cb_t write_status_cb;
    gatt_read_cb_t read_cb;
    gatt_service_handle_t service;
    bool notify_subscribed;
    bool indicate_subscribed;
    uint16_t subscribed_conn_handle;
} gatt_param_t;

static gatt_service_t gatt_services[GATT_MAX_SERVICES];
static int gatt_service_count = 0;
static gatt_param_t gatt_params[GATT_MAX_PARAMS];
static int gatt_param_count = 0;
static struct ble_gatt_svc_def gatt_svr_svcs[GATT_MAX_SERVICES + 1];
static struct ble_gatt_chr_def characteristics[GATT_MAX_PARAMS + 1];
static GattServiceChangeState g_service_change;
static GattNotifyLogLimiterFor<GATT_MAX_PARAMS> g_notify_log_limiter;

static gatt_param_t* gatt_find_param_by_handle(uint16_t attr_handle)
{
    for (int i = 0; i < gatt_param_count; ++i)
    {
        if (gatt_params[i].handle == attr_handle)
        {
            return &gatt_params[i];
        }
    }
    return NULL;
}

static int gatt_svr_write(struct os_mbuf* om, uint16_t min_len, uint16_t max_len,
    void* dst, uint16_t* len)
{
    uint16_t om_len;
    int rc;

    om_len = OS_MBUF_PKTLEN(om);
    if (om_len < min_len || om_len > max_len)
    {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }

    rc = ble_hs_mbuf_to_flat(om, dst, max_len, len);
    if (rc != 0)
    {
        return BLE_ATT_ERR_UNLIKELY;
    }

    return 0;
}

/**
 * Access callback whenever a characteristic/descriptor is read or written to.
 * Here reads and writes need to be handled.
 * ctxt->op tells weather the operation is read or write and
 * weather it is on a characteristic or descriptor,
 * ctxt->dsc->uuid tells which characteristic/descriptor is accessed.
 * attr_handle give the value handle of the attribute being accessed.
 * Accordingly do:
 *     Append the value to ctxt->om if the operation is READ
 *     Write ctxt->om to the value if the operation is WRITE
 **/
static int gatt_svc_access(uint16_t conn_handle, uint16_t attr_handle,
    struct ble_gatt_access_ctxt* ctxt, void* arg)
{
    const ble_uuid_t* uuid;
    int rc;

    switch (ctxt->op)
    {
    case BLE_GATT_ACCESS_OP_READ_CHR:
        if (conn_handle != BLE_HS_CONN_HANDLE_NONE)
        {
            MODLOG_DFLT(INFO, "Characteristic read; conn_handle=%d attr_handle=%d\n",
                conn_handle, attr_handle);
        }
        else
        {
            MODLOG_DFLT(INFO, "Characteristic read by NimBLE stack; attr_handle=%d\n",
                attr_handle);
        }
        uuid = ctxt->chr->uuid;
        if (attr_handle == gatt_svr_chr_val_handle)
        {
            rc = os_mbuf_append(ctxt->om,
                &gatt_svr_chr_val,
                sizeof(gatt_svr_chr_val));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        goto unknown;

    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        if (conn_handle != BLE_HS_CONN_HANDLE_NONE)
        {
            MODLOG_DFLT(INFO, "Characteristic write; conn_handle=%d attr_handle=%d",
                conn_handle, attr_handle);
        }
        else
        {
            MODLOG_DFLT(INFO, "Characteristic write by NimBLE stack; attr_handle=%d",
                attr_handle);
        }
        uuid = ctxt->chr->uuid;
        if (attr_handle == gatt_svr_chr_val_handle)
        {
            rc = gatt_svr_write(ctxt->om,
                sizeof(gatt_svr_chr_val),
                sizeof(gatt_svr_chr_val),
                &gatt_svr_chr_val, NULL);
            ble_gatts_chr_updated(attr_handle);
            MODLOG_DFLT(INFO, "Notification/Indication scheduled for "
                "all subscribed peers.\n");
            return rc;
        }
        goto unknown;

    case BLE_GATT_ACCESS_OP_READ_DSC:
        if (conn_handle != BLE_HS_CONN_HANDLE_NONE)
        {
            MODLOG_DFLT(INFO, "Descriptor read; conn_handle=%d attr_handle=%d\n",
                conn_handle, attr_handle);
        }
        else
        {
            MODLOG_DFLT(INFO, "Descriptor read by NimBLE stack; attr_handle=%d\n",
                attr_handle);
        }
        uuid = ctxt->dsc->uuid;
        if (ble_uuid_cmp(uuid, &gatt_svr_dsc_uuid.u) == 0)
        {
            rc = os_mbuf_append(ctxt->om,
                &gatt_svr_dsc_val,
                sizeof(gatt_svr_chr_val));
            return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
        }
        goto unknown;

    case BLE_GATT_ACCESS_OP_WRITE_DSC:
        goto unknown;

    default:
        goto unknown;
    }

unknown:
    /* Unknown characteristic/descriptor;
     * The NimBLE host should not have called this function;
     */
    assert(0);
    return BLE_ATT_ERR_UNLIKELY;
}

void gatt_svr_register_cb(struct ble_gatt_register_ctxt* ctxt, void* arg)
{
    char buf[BLE_UUID_STR_LEN];

    switch (ctxt->op)
    {
    case BLE_GATT_REGISTER_OP_SVC:
        MODLOG_DFLT(DEBUG, "registered service %s with handle=%d\n",
            ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf),
            ctxt->svc.handle);
        break;

    case BLE_GATT_REGISTER_OP_CHR:
        MODLOG_DFLT(DEBUG, "registering characteristic %s with "
            "def_handle=%d val_handle=%d\n",
            ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf),
            ctxt->chr.def_handle,
            ctxt->chr.val_handle);
        break;

    case BLE_GATT_REGISTER_OP_DSC:
        MODLOG_DFLT(DEBUG, "registering descriptor %s with handle=%d\n",
            ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf),
            ctxt->dsc.handle);
        break;

    default:
        assert(0);
        break;
    }
}

static int gatt_access_cb(uint16_t conn_handle, uint16_t attr_handle,
    struct ble_gatt_access_ctxt* ctxt, void* arg)
{
    gatt_param_t* param = (gatt_param_t*)arg;
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR)
    {
        if (param->read_cb)
        {
            param->read_cb(param, param->value_buf, param->value_len);
        }
        return os_mbuf_append(ctxt->om, param->value_buf, param->value_len);
    }
    else if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR)
    {
        int len = OS_MBUF_PKTLEN(ctxt->om);
        if (len <= param->value_maxlen)
        {
            os_mbuf_copydata(ctxt->om, 0, len, param->value_buf);
            param->value_len = len;
            if (param->write_status_cb)
            {
                return param->write_status_cb(
                    param, param->value_buf, param->value_len);
            }
            if (param->write_cb)
            {
                param->write_cb(param, param->value_buf, param->value_len);
            }
        }
        else
        {
            printf("\x1b[31m" "Error: gatt_access_cb, uuid %X: "
                "Write length exceeds buffer size (%d > %d).\x1b[0m\n", param->uuid.u16.value, len, param->value_len);
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

gatt_param_handle_t gatt_register_characteristics_to_service(
    gatt_service_handle_t service, const ble_uuid_any_t uuid,
    gatt_param_type_t type, ble_gatt_chr_flags flags, const void* init_value, size_t value_size) {

    if (!service || gatt_param_count >= GATT_MAX_PARAMS)
    {
        printf("\x1b[31m" "Error: gatt_register_characteristics_to_service, uuid %X: "
            "Invalid arguments or maximum parameters reached.\x1b[0m\n", uuid.u16.value);
        return NULL;
    }

    gatt_param_t* p = &gatt_params[gatt_param_count];
    p->value_buf = (uint8_t*)calloc(1, value_size);
    if (value_size != 0 && p->value_buf == NULL)
    {
        printf("\x1b[31m" "Error: gatt_register_characteristics_to_service, uuid %X: "
            "Failed to allocate memory for value buffer.\x1b[0m\n", uuid.u16.value);
        return NULL;
    }
    printf("\x1b[34m" "Registering characteristic with UUID %4X to service %4X, index %2d, size: %d\n" "\x1b[0m", uuid.u16.value, service->uuid.u16.value, gatt_param_count, value_size);
    gatt_param_count++;

    p->uuid = uuid;
    p->flags = flags;
    p->type = type;
    if (init_value)
        memcpy(p->value_buf, init_value, value_size);
    p->value_len = value_size;
    p->value_maxlen = value_size;
    p->write_cb = NULL;
    p->write_status_cb = NULL;
    p->read_cb = NULL;
    p->service = service;
    p->notify_subscribed = false;
    p->indicate_subscribed = false;
    p->subscribed_conn_handle = BLE_HS_CONN_HANDLE_NONE;

    service->char_count++;
    return p;
}

gatt_service_handle_t gatt_register_service(const ble_uuid_any_t uuid)
{
    if (gatt_service_count >= GATT_MAX_SERVICES)
        return NULL;
    gatt_service_t* svc = &gatt_services[gatt_service_count++];
    svc->uuid = uuid;
    svc->char_count = 0;
    svc->characteristics = NULL;
    return svc;
}

// Look up the actual subscribed link at every send. A bond or a restored CCCD
// is not proof that this connection has finished encryption.
static bool notification_link_ready(gatt_param_handle_t handle, uint16_t connection_handle)
{
    if ((handle->flags & GATT_CHR_F_NOTIFY_INDICATE_ENC) == 0)
        return true;
    struct ble_gap_conn_desc connection{};
    return ble_gap_conn_find(connection_handle, &connection) == 0 &&
           connection.sec_state.encrypted;
}

esp_err_t gatt_notify(gatt_param_handle_t handle, const void* new_value, size_t len)
{
    int rc;
    const auto setResult = gatt_set_value(handle, new_value, len);
    if (setResult != ESP_OK)
        return setResult;
    
    const uint16_t connection_handle = handle->subscribed_conn_handle;
    if (!handle->notify_subscribed || connection_handle == BLE_HS_CONN_HANDLE_NONE)
    {
        return ESP_OK;
    }

    if (!notification_link_ready(handle, connection_handle))
        return ESP_ERR_INVALID_STATE;

    rc = ble_gatts_notify(connection_handle, handle->handle);
    if (rc != 0 && rc != BLE_HS_ENOTCONN) {
        switch (g_notify_log_limiter.recordFailure(
                    connection_handle))
        {
        case GattNotifyLogLimiter::Decision::individual:
            RTOS_LOGW(
                BLE,
                "Notify rc=%d uuid=%04X",
                rc,
                static_cast<unsigned int>(handle->uuid.u16.value));
            break;
        case GattNotifyLogLimiter::Decision::suppressionSummary:
            RTOS_LOGW(
                BLE,
                "Notify rc failures suppressed conn=%u",
                static_cast<unsigned int>(connection_handle));
            break;
        case GattNotifyLogLimiter::Decision::suppressed:
            break;
        }
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t gatt_notify_custom(
    gatt_param_handle_t handle, const void *value, size_t len)
{
    if (!handle || (len != 0 && value == nullptr) || len > UINT16_MAX)
        return ESP_ERR_INVALID_ARG;

    const uint16_t connection_handle = handle->subscribed_conn_handle;
    if (!handle->notify_subscribed ||
        connection_handle == BLE_HS_CONN_HANDLE_NONE)
    {
        return ESP_OK;
    }

    if (!notification_link_ready(handle, connection_handle))
        return ESP_ERR_INVALID_STATE;

    struct os_mbuf *payload =
        ble_hs_mbuf_from_flat(value, static_cast<uint16_t>(len));
    if (payload == nullptr)
        return ESP_ERR_NO_MEM;

    const int rc = ble_gatts_notify_custom(
        connection_handle, handle->handle, payload);
    if (rc != 0 && rc != BLE_HS_ENOTCONN)
    {
        printf(
            "\x1b[31m"
            "Error custom-notifying characteristic for %X: %d, handle %d\n"
            "\x1b[0m",
            handle->uuid.u16.value,
            rc,
            handle->handle);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t gatt_set_value(
    gatt_param_handle_t handle, const void *new_value, size_t len)
{
    if (!handle)
        return ESP_ERR_INVALID_ARG;
    return gatt_store_value(
        handle->value_buf,
        handle->value_maxlen,
        handle->value_len,
        new_value,
        len)
        ? ESP_OK
        : ESP_ERR_INVALID_ARG;
}

bool gatt_is_notify_subscribed(gatt_param_handle_t handle)
{
    // Keep the subscription-only contract; readiness also checks live security.
    return handle && handle->notify_subscribed &&
           handle->subscribed_conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

bool gatt_is_notify_ready(gatt_param_handle_t handle)
{
    if (!handle || !handle->notify_subscribed)
        return false;
    const uint16_t connection_handle = handle->subscribed_conn_handle;
    if (connection_handle == BLE_HS_CONN_HANDLE_NONE)
        return false;
    struct ble_gap_conn_desc connection{};
    return ble_gap_conn_find(connection_handle, &connection) == 0 &&
           ((handle->flags & GATT_CHR_F_NOTIFY_INDICATE_ENC) == 0 ||
            connection.sec_state.encrypted);
}

esp_err_t gatt_schedule_service_changed(
    uint16_t start_handle, uint16_t end_handle)
{
    if (start_handle == 0 || end_handle == 0 || start_handle > end_handle)
        return ESP_ERR_INVALID_ARG;
    return g_service_change.schedule(start_handle, end_handle)
        ? ESP_OK
        : ESP_ERR_INVALID_STATE;
}

bool gatt_service_changed_applied(void)
{
    return g_service_change.applied();
}

void gatt_apply_scheduled_service_change(void)
{
    uint16_t start_handle = 0;
    uint16_t end_handle = 0;
    if (!g_service_change.pending(start_handle, end_handle))
        return;

    ble_svc_gatt_changed(start_handle, end_handle);
    g_service_change.markApplied();
}

void gatt_update_subscription_state(uint16_t conn_handle, uint16_t attr_handle,
    bool notify_enabled, bool indicate_enabled)
{
    gatt_param_t* param = gatt_find_param_by_handle(attr_handle);
    if (!param)
    {
        return;
    }

    param->notify_subscribed = notify_enabled;
    param->indicate_subscribed = indicate_enabled;
    if (notify_enabled || indicate_enabled)
    {
        param->subscribed_conn_handle = conn_handle;
    }
    else
    {
        param->subscribed_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    }
}

void gatt_clear_subscription_state(uint16_t conn_handle)
{
    g_notify_log_limiter.resetConnection(conn_handle);
    for (int i = 0; i < gatt_param_count; ++i)
    {
        if (gatt_params[i].subscribed_conn_handle == conn_handle)
        {
            gatt_params[i].notify_subscribed = false;
            gatt_params[i].indicate_subscribed = false;
            gatt_params[i].subscribed_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        }
    }
}

esp_err_t gatt_register_write_cb(gatt_param_handle_t handle, gatt_write_cb_t cb) {
    if (!handle) return ESP_ERR_INVALID_ARG;
    gatt_param_t* param = (gatt_param_t*)handle;
    param->write_cb = cb;
    param->write_status_cb = NULL;
    return ESP_OK;
}
esp_err_t gatt_register_write_status_cb(
    gatt_param_handle_t handle, gatt_write_status_cb_t cb) {
    if (!handle) return ESP_ERR_INVALID_ARG;
    gatt_param_t* param = (gatt_param_t*)handle;
    param->write_cb = NULL;
    param->write_status_cb = cb;
    return ESP_OK;
}
esp_err_t gatt_register_read_cb(gatt_param_handle_t handle, gatt_read_cb_t cb) {
    if (!handle) return ESP_ERR_INVALID_ARG;
    gatt_param_t* param = (gatt_param_t*)handle;
    param->read_cb = cb;
    return ESP_OK;
}

const ble_uuid_any_t *gatt_get_primary_service_uuid()
{
    return &gatt_services[0].uuid;
}

int gatt_svr_init(void)
{
    int svc_index = 0;
    int chr_index = 0;

    for (int s = 0; s < gatt_service_count; ++s)
    {
        gatt_service_t* svc = &gatt_services[s];

        svc->characteristics = &characteristics[chr_index];
        int local_char_count = 0;

        for (int i = 0; i < gatt_param_count; ++i)
        {
            gatt_param_t* p = &gatt_params[i];
            if (p->service == svc)
            {
                characteristics[chr_index++] = (struct ble_gatt_chr_def){
                    .uuid = &p->uuid.u,
                    .access_cb = gatt_access_cb,
                    .arg = p,
                    .flags = p->flags & ~GATT_CHR_F_WRITE_SYNC,
                    .val_handle = &p->handle };
                local_char_count++;
            }
        }

        characteristics[chr_index++] = (struct ble_gatt_chr_def){};

        gatt_svr_svcs[svc_index++] = (struct ble_gatt_svc_def){
            .type = BLE_GATT_SVC_TYPE_PRIMARY,
            .uuid = &svc->uuid.u,
            .characteristics = svc->characteristics };
    }

    gatt_svr_svcs[svc_index] = (struct ble_gatt_svc_def){};

    // Print the whole gatt_service_t with characteristics
    // for (int i = 0; i < gatt_service_count; ++i)
    // {
    //     gatt_service_t* svc = &gatt_services[i];
    //     printf("Service %2d: UUID %4X, Characteristics %d\n", i, svc->uuid.u16.value, svc->char_count);
    //     for (int j = 0; j < svc->char_count; ++j)
    //     {
    //         gatt_param_t* p = &gatt_params[j];
    //         printf("  Characteristic %d: UUID %4X, Flags %02X\n", j, p->uuid.u16.value, p->flags);
    //     }
    // }

    ble_svc_gap_init();
    ble_svc_gatt_init();
    //ble_svc_ans_init();
    // ble_svc_bas_init(); // TODO: Create a callback for initialization of 
    // additional services

    int rc = ble_gatts_count_cfg(gatt_svr_svcs);
    if (rc != 0)
    {
        return rc;
    }

    rc = ble_gatts_add_svcs(gatt_svr_svcs);
    if (rc != 0)
    {
        printf("%s: Error adding services: %d\n", __func__, rc);
        return rc;
    } 
    /* Setting a value for the read-only descriptor */
    gatt_svr_dsc_val = 0x99;

    return 0;
}

void gatt_svr_deinit(void)
{
    ble_svc_gatt_deinit();
    ble_svc_gap_deinit();
    g_service_change.reset();
}

#endif // CONFIG_BT_ENABLED

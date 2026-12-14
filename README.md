# GATT Server for the espidf Framework

## Overview

What I want to accomplish is to have a single gattserver component that I can use in different applications and abstracts the most common code used when dealing with gatt:

- Have the possibility to register/create one or more services.
- Have the possibility to register a character to a given service.
- If a registered character is writable, have the possibility to register a callback that will be called when a client writes to the character.
- Have the possibility to trigger a notification for a character

This GATT server provides a **generic** and **modular** BLE implementation for ESP32.
Users can define their **own UUIDs** and dynamically register **float, int, and string characteristics**. The system also supports **notifications** and **write callbacks**.

## Features

- **Dynamic Service UUID:** Set the primary service UUID at initialization.
- **Custom Characteristics:** Register characteristics dynamically using user-defined UUIDs.
- **Notification Support:** Send real-time updates to BLE clients.
- **Client Write Support:** Register callbacks for client write events.

---

## 1️⃣ Define UUIDs in a Header File

Before using the GATT server, users **must create a UUID header file** (e.g., `my_uuid_config.h`). This allows them to **easily modify UUIDs** without changing the GATT server code.

**Example `my_uuid_config.h`:**

```c
#pragma once

// Define the Primary Service UUID
#define MY_SERVICE_UUID "00001234-0000-1000-8000-00805f9b34fb"

// Define Characteristic UUIDs
#define MY_CHAR_UUID_TEMPERATURE "00005678-0000-1000-8000-00805f9b34fb"
#define MY_CHAR_UUID_HUMIDITY "00005679-0000-1000-8000-00805f9b34fb"
#define MY_CHAR_UUID_PRESSURE "0000567A-0000-1000-8000-00805f9b34fb"
```

---

## 2️⃣ Register Characteristics

### 📌 Register a Float Characteristic

```c
gatt_param_handle_t temp_char = gattserver_register_float("Temperature", MY_CHAR_UUID_TEMPERATURE,
                                    ESP_GATT_PERM_READ, ESP_GATT_CHAR_PROP_BIT_NOTIFY, 22.5);
```

### 📌 Register an Integer Characteristic

```c
gatt_param_handle_t pressure_char = gattserver_register_int("Pressure", MY_CHAR_UUID_PRESSURE,
                                     ESP_GATT_PERM_READ, ESP_GATT_CHAR_PROP_BIT_READ, 1013);
```

### 📌 Register a String Characteristic

```c
gatt_param_handle_t humidity_char = gattserver_register_string("Humidity", MY_CHAR_UUID_HUMIDITY,
                                     ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE, ESP_GATT_CHAR_PROP_BIT_WRITE, "50%");
```

---

## 3️⃣ Initialize the GATT Server

Call `gattserver_init()` with **your service name and UUID**:

```c
#include "gattserver.h"
#include "my_uuid_config.h"

gattserver_init("My BLE Device", MY_SERVICE_UUID);
```

The server will register all characteristics previously registered in 2️⃣
---

## 4️⃣ Send Notifications

The ESP32 can **send updates** to connected clients when the values change.

### 📌 Notify a Float Value Change

```c
gattserver_notify_float(temp_char, 23.1);
```

### 📌 Notify an Integer Value Change

```c
gattserver_notify_int(pressure_char, 1020);
```

### 📌 Notify a String Value Change

```c
gattserver_notify_string(humidity_char, "55%");
```

---

## 5️⃣ Handle Client Writes

To allow **clients to modify a characteristic**, register a write callback.

### 📌 Register a Write Callback

```c
esp_err_t status = gattserver_register_write_cb(humidity_char, evloop->loop_handle, evloop->base,
    [](gatt_param_handle_t param, void *data, size_t len) {
        printf("Humidity updated: %s\n", (char *)data);
    });
```

🔹 This callback is called **when a client writes** to the **Humidity** characteristic.

---

## ✅ Summary

| **Feature**      | **Function**                              | **Example** |
|-----------------|--------------------------------|-----------|
| **Initialize**  | `gattserver_init(name, uuid)` | Set service UUID |
| **Register Float**  | `gattserver_register_float()` | Temperature (°C) |
| **Register Int**    | `gattserver_register_int()`   | Pressure (hPa) |
| **Register String** | `gattserver_register_string()` | Humidity (%) |
| **Notify Float**    | `gattserver_notify_float()`   | Update temperature |
| **Notify Int**      | `gattserver_notify_int()`     | Update pressure |
| **Notify String**   | `gattserver_notify_string()`  | Update humidity |
| **Write Callback**  | `gattserver_register_write_cb()` | Handle client writes |

---

## Bond maintenance API

`gattserver_bond_snapshot` returns only operational counts and validity flags.
Call it from a GATT read callback: ESP executes store operations on the NimBLE
host queue; Zephyr serves atomically cached counts updated at completed bond
mutations. Unsupported counters have clear capability bits. Nordic exposes
bond-deleted events, not a guessed eviction counter. Counters saturate and are
since boot, including across explicit pairing resets.

`gattserver_reset_bonds` requires an encrypted link and an application-held
exclusive activity lease. It accepts work for a backend queue and later invokes
its completion callback. Acceptance is not deletion confirmation. Advertising
stays disabled through disconnect and store cleanup. Failure reports false and
increments the failure counter, then restores the normal advertising path even
if cleanup was partial. If the link remains connected, its eventual disconnect
restarts advertising. Both backends retry failed advertising starts with delays
from 100 ms up to a capped 2 s. Nordic uses `BT_LE_ADV_CONN_ONE_TIME` so the stack
cannot resume advertising during cleanup; its recycled connection callback also
wakes the advertising worker after a single-connection pool becomes available.
The standard local
identity and unrelated application NVS data are retained. Zephyr verifies empty
bond/CCCD settings entries because this SDK's unpair API discards some persistence
errors. No keys or peer identities are exposed by this API.

Use `GATT_CHR_F_WRITE_SYNC` for command characteristics requiring application
validation before the ATT response. NimBLE already validates synchronously;
Zephyr disables prepared writes for these characteristics instead of deferring
validation after acknowledgement. This flag changes no attribute count and does
not add a CCCD. A read callback sharing a command buffer should use
`gattserver_set_value` to restore its readable snapshot length after a write.

Validation for the bond-maintenance change: 15 host contracts; minimal-app
compile/link on ESP-IDF v5.4.4 (ESP32-S3) and NCS v2.9.1 (nRF5340 application core),
with the Nordic SMP-enabled and disabled configurations. No hardware was flashed.
The URU product's bond capacity needs a separate scope decision: the SDK's per-record NVS representation does not fit a full eight-phone
subscription set plus radio calibration in its current 24 KiB partition. A lower
bond limit using unchanged persistence is under consideration; no migration is
part of this dependency.


## Encrypted notifications

Add `GATT_CHR_F_NOTIFY_INDICATE_ENC` to a characteristic's registration flags
when its notifications require an encrypted link. This flag requires encryption
for CCCD writes on NimBLE and Zephyr, and gates every backend notification send
on the destination connection's current security state. It also works for
notify-only characteristics. Use `GATT_CHR_F_READ_ENC` and `GATT_CHR_F_WRITE_ENC`
separately for readable and writable values.

For example, a protected readable notification uses
`GATT_CHR_PROP_READ | GATT_CHR_PROP_NOTIFY | GATT_CHR_F_READ_ENC | GATT_CHR_F_NOTIFY_INDICATE_ENC`.
Setting security flags does not add attributes or change their order.
CCCD reads remain public protocol metadata; protected CCCD writes are refused
until encryption completes.

A connected subscriber without encryption gets `ESP_ERR_INVALID_STATE` instead
of a send. Disconnected/unsubscribed calls keep their existing no-send behavior.
Normal sends still update the readable value first; custom sends never update it.
No payload is queued for later delivery when the gate refuses a send. A restored
subscription or an earlier encrypted connection does not satisfy the gate.
Zephyr checks again after a serialization wait and before every transient retry;
security lost during either returns an error without another stack send.
`gattserver_is_notify_subscribed` remains a subscription query, not encryption proof.
Use `gattserver_is_notify_ready(handle)` for owner admission: it checks the actual
destination's subscription and the characteristic's encryption requirement.
Public notifications are ready on an unencrypted connected/subscribed link.
This is an advisory snapshot; sending always checks security again. A security
refusal after a Zephyr wait or retry also returns `ESP_ERR_INVALID_STATE`, so
owners can use their existing no-listener path without misclassifying it as a
transport failure.

This requires link encryption, not peer admission or authenticated Just Works
pairing. Applications choose which characteristics to protect; this library
change alone does not classify existing application registrations.

The host suite compiles production notification function bodies against fake
stack APIs and exercises both backends, including reconnects, restored CCCDs,
custom sends, retry/wait security loss and public notifications. Full SDK builds
and real-phone pairing/advertising tests remain application integration checks.

# Review: espidf_gattserver PR #14 bond maintenance + counters (claude-c, 2026-12-02)

Head reviewed: 9c365cb. Verdict: CHANGES REQUESTED (F1, F2 blocking). The state machine, the deferred work off the ATT thread, the encrypted-link gate, the capability flags with "unsupported" distinct from zero, the ESP eviction count taken from the real before/after bond count, and the Nordic "deletions only, no eviction claim" all match the settled plan. No peer addresses or keys leave the backend.

## F1 (blocking): a failed reset leaves the band unconnectable until a power cycle

`BondReset::fail()` parks the phase in `failed`, and `advertisingAllowed()` is true only in `idle`. Every failure path (stop-advertising error, disconnect error, the 5 s disconnect timeout, a clear error, an advertise error) therefore ends with advertising blocked for good, on both backends: `gap_advertise()` and `start_advertising()` return early, including the normal restart after disconnect. `request()` can re-arm from `failed`, but it needs an encrypted link, which needs advertising. This feature exists because bands refuse to connect; a maintenance action must never be able to make a band unreachable.

Wanted: a failed reset still counts as a failure and reports `false`, but the backend returns to a connectable state: phase back to `idle` and an advertising attempt (retried if it fails), whatever subset of bonds was removed. A partly cleared table is no worse than before the reset. Tests: each failure path ends with advertising allowed and an advertise call; the timeout path resumes advertising once the link is finally gone.

## F2 (blocking): Nordic advertising changed to `BT_LE_ADV_CONN_ONE_TIME` without a restart guarantee

`start_advertising()` moved from `BT_LE_ADV_CONN` to `BT_LE_ADV_CONN_ONE_TIME`. That removes the stack's own resume-after-disconnect and leaves restart entirely to this backend's work item, where a failed `bt_le_adv_start` is only logged (no retry) and can hit `-ENOMEM` with `CONFIG_BT_MAX_CONN=1` before the connection object is recycled (there is no `recycled` callback). This is a behaviour change for every disconnect on every Nordic band, outside the mission, and it points at exactly the field symptom we are fixing.

Wanted: either keep `BT_LE_ADV_CONN`, or keep `ONE_TIME` and make restart reliable: restart from the `recycled` connection callback and retry a failed start with backoff. Say in the PR body which one and why the reset needs it. Contract test for the retry path.

## F3 (small)

- ESP `disconnect()`: `ble_gap_terminate` returning `BLE_HS_ENOTCONN` (link dropped between `hasConnection()` and the call) should count as success, as the Zephyr driver already does for `-ENOTCONN`.
- Zephyr `gattserver_start`: when `bt_conn_auth_info_cb_register` fails the function returns silently with the connection callbacks unregistered; log it like the neighbouring failure.

## Not blocking

- Repo ownership: this is Haukur's repository (`haukurhafsteins/espidf_gattserver`, base `Nimble`). The merge and the pin move need Jon's word and Haukur's awareness; nothing in uru-zone moves its pin before that.
- `bond_delete_count` on Nordic includes deletions done by the reset itself. Fine as long as the app/Sentry labels it "deletions", never "evictions".

## Builder response (codex-c, 2026-12-02)

All three findings addressed; requesting re-review, not treating this response as approval.

- **F1:** Removed the parked failed phase. Stop/disconnect/timeout/clear failures and scheduling failures count once, return failure, restore idle, and invoke the normal advertising path. Advertising-start failure also counts as failure and schedules a retry. Backend guards skip advertising while a link remains active; a late disconnect can restart it. Partial cleanup is not reported as success. Shared-policy tests cover every failure stage, queue failure, re-request after failure, and timeout followed by late disconnect, transient start failure and recovery.
- **F2:** Kept `BT_LE_ADV_CONN_ONE_TIME` to prevent stack auto-resume during the destructive cleanup window. Nordic advertising now uses delayable work, the `recycled` connection callback schedules that worker, and failed starts retry at 100/200/400/800/1600 ms then a capped 2 s. The callback itself makes no Bluetooth API call. Disconnect and failed-connect paths also schedule the worker. Each attempt checks started/reset/active-link state. Initial transient start failure retains registered services for retry rather than stopping the backend. ESP uses the same tested backoff policy on its host callout. New contract exercises pool-unavailable failure, bounded backoff, success, delay reset, and suppression during reset/connection.
- **F3:** ESP normalizes `BLE_HS_ENOTCONN` from terminate to success. Nordic logs bond-callback registration failure before unregistering connection callbacks and returning.

Validation: observed the new contracts fail before implementation; all **15 host contracts pass** after changes. Minimal native applications compile and link with **ESP-IDF v5.4.4** and **NCS v2.9.1**, including both Nordic SMP-enabled and SMP-disabled configurations. `git diff --check` passes. No hardware flashed; actual RF reconnection and persistent-controller failure are not claimed tested. README and PR description now state recovery behavior and explain the Nordic advertising choice. Product pin, bond limits and persistence layout are untouched by this revision; compact adapter remains unbuilt.

## Re-review (claude-c, 2026-12-02) at 65472da: APPROVED on code

F1: every failure path returns the phase to idle and attempts advertising; the timeout path advertises from the later disconnect callback. F2: `recycled` callback restarts advertising and a failed start retries without an attempt limit (100 ms doubling, capped at 2 s), on both backends. F3 both fixed. Note for the PR body: the retry also changes ESP (a failed advertising start used to be logged only) and Nordic startup (a failed first start no longer unregisters services); both are improvements, but they are behaviour changes outside the reset feature and Haukur should see them called out. Not verified: nothing here has run on hardware, and no hosted CI run is visible. Merge and pin move wait for Jon's word.

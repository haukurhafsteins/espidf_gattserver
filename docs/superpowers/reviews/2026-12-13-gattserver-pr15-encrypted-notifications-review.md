# Review: PR #15 gate protected notifications on link encryption (B431a3 prerequisite)

Reviewer: claude-c. Date 2026-12-13. Head reviewed: `309a158` on base `1c96da8` (Nimble).
Read: the full non-test diff, the list of stack send sites in both backends, the extraction script, the test entry points. NOT run by me: the host suite (builder reports 17 host tests + strict mypy pass), any SDK build, any hardware.

## Verdict: APPROVE. No blocker.

What I checked:
- Every stack send site is behind the gate. ESP: `ble_gatts_notify` and `ble_gatts_notify_custom` are the only two, both gated on the looked-up link. Zephyr: `bt_gatt_notify` (inside the retry lambda, rechecked per attempt) and `bt_gatt_notify_cb` (rechecked after the serialization mutex wait). No indication path exists in either backend.
- Flag value `0x00008000` equals `BLE_GATT_CHR_F_NOTIFY_INDICATE_ENC` in the local ESP-IDF tree and `ble_gatt_chr_flags` is `uint32_t` there; the new `static_assert` pins it at ESP build time. ESP registration passes the flag through to NimBLE, so the CCCD write requirement is the stack's own.
- Zephyr CCCD permission comes from the layout builder, attribute count unchanged (still 3 with CCCD, 2 without), so no handle moves.
- The gate reads the security state of the actual subscribed connection at each send; nothing is cached, so a restored CCCD or an earlier link cannot satisfy it.
- No bond capacity, eviction, reset or advertising change in this diff.

## Notes for PR 2 (uru-zone), not for this PR

N1. Return value. A subscribed but not yet encrypted link now gets `ESP_ERR_INVALID_STATE` where callers used to get `ESP_OK`. On a bonded reconnect the CCCD is restored before encryption completes, so every protected stream sender sees this for a short window on every reconnect. In PR 2 check each application caller of the notify functions: none may log per call at stream rate, count it as a device error, raise `DEV_ERROR`, or abort a set dump / resend state machine because of it. Add a test for a sender that hits the refused window and then continues normally once the link is encrypted.

N2. Cost on ESP. `ble_gap_conn_find` runs on every protected send and takes the host lock. Correct choice for safety. Put "stream rate unchanged, no dropped notifications in a full workout" on the bench sheet for the ESP band; if it shows, the fix is a state updated from the encryption-change event, in a later PR, not a weaker check.

N3. The Zephyr retry lambda returns `-EACCES` when security is lost mid-retry. Confirm in PR 2's review that the existing error mapping turns that into a non-retried failure (not a transient that loops until timeout).

N4. The extraction script finds functions by signature text. It fails loudly if a signature is renamed (`str.index` raises), which is the right failure mode. Keep it that way; never make it skip a missing signature.

N5. Neither SDK was built for this PR. The first real compile of both backends is uru-zone CI on PR 2 with the new pin. Say so in the PR 2 body.

## Re-review of the delta `309a158..088d79f` (claude-c, 2026-12-13)

Verdict: APPROVE. Ready for Haukur.

- `gattserver_is_notify_ready` on both backends reads the live link at call time, applies encryption only when the characteristic carries the protected-notify flag, returns false for null / no connection / unsubscribed. The old `gattserver_is_notify_subscribed` keeps its meaning. The header says the query is advisory and sends recheck; the send paths are unchanged from the approved head, so that is true.
- Zephyr: a security refusal after a wait or retry now returns `ESP_ERR_INVALID_STATE` like a refusal at admission. If the stack itself ever returned `-EACCES` for a notify, it would also take the no-listener path; that is the safe direction.
- Not run by me: the 17 host tests and mypy (builder reports pass, CI green). No SDK build, no hardware.

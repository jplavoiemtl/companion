# Smoke-test re-check (round 2): `tools/usb_log_get.ps1`

Reviewer: Claude
Model: claude-opus-5-5
Reasoning effort: high

Scope: `tools/usb_log_get.ps1` at `88609cc`, checked against the framing in
`src/diagnostics/diagnostics_usb.cpp` (lines 240, 370-404).

## Round 1 findings

| Finding | Status | Where |
|---|---|---|
| `@@ERR` frames not matched | Resolved. `StartsWith('@@ERR')` matches every firmware error frame | `:55` |
| `@@END` accepted without `@@BEGIN` | Resolved. `-and $inXfer` is required, and a stale footer goes to `$other`. The firmware always sends `@@BEGIN` first (`:380`), so a real transfer is unaffected | `:55` |
| Stale input before the command | Resolved. `DiscardInBuffer()` clears both the driver buffer and the .NET internal buffer before `Write` | `:40` |
| No write timeout | Resolved. `WriteTimeout = 5000` is set before `Open()`. A timeout throws inside `try`, so `finally` still closes the port | `:30` |
| Relative `-OutFile` / `-BootFile` | Resolved. `GetUnresolvedProviderPathFromPSPath` uses PowerShell's current location, works in 5.1, and runs before the port opens | `:19-20` |
| `$other` emitted one item per line | Resolved. A single joined string again, so output element 2 is the whole block | `:74` |

## New issues

No material findings. Three nits, all plausible and minor:

1. `:38-40`: with `-BootWait > 0`, output that arrives after the last `ReadExisting()` (up to
   about 100 ms) is discarded and never reaches `-BootFile`. One final `ReadExisting()` before
   `WriteAllText` would keep it.
2. `:50`: a second `@@BEGIN` does not reset `$ms`, `$crc` or `$dataLines`. If stale `@@BEGIN` /
   `@@D` lines arrive after the discard, CRC-32 still reports `MISMATCH`, so no corrupt file is
   saved. It is fail-safe, not silent.
3. `:74`: an empty `$other` now prints one blank line where it used to print nothing. This is
   cosmetic only.

Pre-existing, not a regression: `@@STATUS` and `@@USB` replies do not end the loop, so any
command other than `log list` or `log get` waits the full `-Timeout`.

**Verdict:** all Round 1 findings are resolved, and I found no regression in Windows
PowerShell 5.1. The script is ready to use.

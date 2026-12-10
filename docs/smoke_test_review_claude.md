# Smoke-test code review: `tools/usb_log_get.ps1`

Reviewer: Claude
Model: claude-opus-5-5
Reasoning effort: high

Scope: `tools/usb_log_get.ps1` at `fb62576`, checked against the framing in
`src/diagnostics/diagnostics_usb.cpp`.

**Q1, recent change (`List[string]`, skip empty lines): no bug.** `List[string].Add()` returns
void, so nothing leaks into the pipeline (an `ArrayList` would have). Empty lines are expected:
every firmware frame is `"\n@@X ...\n"`, so each data line is followed by an empty line. Printing
`$other` writes one line per item, and an empty list prints nothing.

## Findings

1. **Error frames are never recognized** (`tools/usb_log_get.ps1:52`, confirmed). The script
   looks for `@@ERROR`, but the firmware sends `@@ERR reason=...` (`diagnostics_usb.cpp:240`,
   `:370`, `:372`). Failure scenario: `log get 99` (not found), `busy`, `aborted` or `stalled`
   leaves the loop running until the 300 s `-Timeout`. The script then prints
   `RESULT: timeout`, and the real `@@ERR` line only shows among the other lines. Fix: match
   `'@@ERR'` (this prefix also covers `@@ERROR`). Pre-existing, not from `fb62576`.
2. **A relative `-OutFile` or `-BootFile` can land in the wrong folder** (`:36`, `:65`,
   confirmed: Windows PowerShell 5.1 behavior). `[IO.File]::WriteAllBytes` uses the .NET
   process directory, which `cd` / `Set-Location` does not change. Failure scenario:
   `-OutFile current.log` after `cd E:\...\companion` writes the file to the folder where
   PowerShell started (for example the user profile), and `RESULT: OK` gives no hint. Fix:
   `$OutFile = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutFile)`.
   The header examples use absolute paths, so they work.
3. **Old buffered input is not discarded before sending the command** (`:38`, plausible). The
   shared `AGENTS.md` notes that Windows can deliver old lines when a port is reopened. With
   `-BootWait 0` nothing reads them first. Failure scenario: a leftover `@@END` or `@@ERR` from
   an earlier interrupted run ends the loop at once with `MISMATCH` or a wrong result, and old
   `@@BEGIN` / `@@D` lines can mix into the new transfer. CRC-32 catches mixed data, so the
   download fails rather than saving a corrupt file. Fix: `$p.DiscardInBuffer()` just before
   `$p.Write(...)`.

Minor notes, not findings: the CRC-32 table, final XOR and `X8` format match the firmware's
`%08lX`. A malformed `@@D` line throws (because `$ErrorActionPreference = 'Stop'`) and the port
is still closed by `finally`. Timeout and mismatch exit with code 0. `-Timeout` limits the total
time, not idle time, so a 2 MB archive (about 3 minutes) leaves little margin under the 300 s
default.

**Verdict:** the recent change is correct. Fix finding 1 (a small, confirmed bug that blocks
for 5 minutes); findings 2 and 3 are worth a line each.

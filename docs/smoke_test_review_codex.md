# Smoke-test review of USB log retrieval
Reviewer: Codex
Model: gpt-6.2-sol
Reasoning effort: high

- **Medium, confirmed with synthetic input** (`tools/usb_log_get.ps1:47–65`). An
  `@@END bytes=0 lines=0 crc32=00000000` received before any `@@BEGIN` reports
  `RESULT: OK`. If a stale empty-transfer footer arrives first, the script
  stops reading and can overwrite `-OutFile` with zero bytes. Require a start
  marker before accepting a transfer footer.
- **Medium, confirmed timeout gap** (`tools/usb_log_get.ps1:27–43`). Windows
  PowerShell 5.1 leaves `SerialPort.WriteTimeout` at infinite. If the driver
  stalls during the command write, the script can hang before `-Timeout`
  starts. Set a finite write timeout. A physical write stall was untested.
- **Low, confirmed output compatibility change** (`tools/usb_log_get.ps1:41–55,71`).
  PowerShell emits one string per retained line. A caller that captures the
  output and reads element 2 gets just the first diagnostic line, where it
  previously got the full block. Bare CRLF lines are skipped as intended.
  Join the retained lines at output if callers need the original shape.

**Verdict.** The CRC-32 known vector passed in PowerShell 5.1. Guard the transfer
footer and bound the write before relying on unattended downloads.

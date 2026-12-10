# Smoke-test code review prompt: `tools/usb_log_get.ps1`

This is a small smoke test of JP's T3 Code multi-reviewer workflow (Neon as
author/coordinator, Claude Opus 5.5 high and Codex GPT-6.2 sol high as parallel
reviewers). Keep the review brief and focused.

## Scope

Review only [tools/usb_log_get.ps1](file:///E:/DataJPL/arduino/arduino_maker/companion/tools/usb_log_get.ps1) (71 lines).

## Specific Questions

1. Any bug or edge case in the recent change (`$other` changed from
   `StringBuilder` to `List[string]` and ignoring empty lines)?
2. Any Windows PowerShell 5.1 reliability issue in serial reading, framing
   (`@@BEGIN` / `@@D` / `@@END`), or CRC-32 verification?

## Output Requirements

- Keep it short (target under ~40 lines): title, required identity header
  (`Reviewer`, `Model`, `Reasoning effort`), up to 3 concrete findings (or "No
  material findings") with file/line, concrete failure scenario, and confidence
  (`confirmed` or `plausible`), plus a one-line verdict.
- Do not open secret files (`secrets*.h`, `secrets_private.*`, `shared_data.h`,
  `private/`, `build/`, `logs/`). Write `<redacted>` for any IP, URL, token,
  or password.
- Review only: do not edit any other file, do not commit, do not build or flash.

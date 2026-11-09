# Code review: remote image push disabled

Repository: companion, branch `main`. Review the uncommitted diff (`git diff`) plus the untracked
file `docs/remote_image_push_disabled.md`. Read `AGENTS.md` and `../AGENTS.md` first.

## The change

JP's request: camera detections must no longer start the automatic still-then-Live sequence. The
Live button must keep working. The code must stay in the source so the feature can be restored.

- `companion.ino`: the first `NetTopics` entry is `nullptr` instead of `MQTT_IMAGE_TOPIC`, and
  `requestLatestImage(true);` in `callbackMqtt()` is commented out.
- `AGENTS.md`, `docs/car_testing/field_journal.md`: documentation of the change.
- `docs/remote_image_push_disabled.md`: description and restore steps.
- `tools/tests/media_admission.test.cjs`: one source-contract check inverted.

JP built the CAR firmware from this diff, flashed it, and reports it works in the car.
`secrets.h` is gitignored and now selects CAR; that is intended.

## Questions

1. Is a `nullptr` image topic safe everywhere the topics are used? Read `src/net/net_worker.cpp`,
   `src/net/net_module.cpp` and any other reader of `NetTopics` or `topics.image`. Consider
   connect, subscribe, receive, dispatch, reconnect and diagnostics.
2. Is the sequence fully disabled in both HOME and CAR builds? Is any other path able to start
   `motion_handover` or set `motionTriggered`?
3. Are the Live, Latest and Back buttons, power and energy updates, and the module's own motion
   publishing unaffected?
4. Do the restore steps in `docs/remote_image_push_disabled.md` fully and correctly restore the
   previous behavior? Is any step missing or wrong?
5. Is the log guidance in that document accurate, especially that
   `MQTT_SUBSCRIBE category=image accepted=1` still appears?
6. Is the inverted test check reasonable? Do all of `tools/tests/*.cjs` pass under `node`?

## Output

Write the complete review to `docs/remote_image_push_disabled_code_review_codex.md`. For each
finding give the file and line, what is wrong, the concrete failure scenario, and whether it is
confirmed by reading code or only plausible. If there are no findings, say so plainly and list
what you checked and which tests you ran.

Review only: do not edit any other file and do not commit. Do not build or flash firmware.

# Remote image push disabled code review

## Result

No firmware correctness findings. Two low-priority documentation findings.

Reviewed the uncommitted diff on `main` and `docs/remote_image_push_disabled.md`.

## Findings

### P3 — Restore verification lists the log events in the wrong order

**Location** — `docs/remote_image_push_disabled.md`, lines 59–60.

The document says to expect `MQTT_IMAGE result=accepted`, then `IMAGE_BEGIN trigger=mqtt`. In `src/image/image_fetcher.cpp`, `requestLatestImage()` calls `imageBegin()` at line 672 before recording the accepted notification at line 676.

After restoration, a successful notification produces this order.

1. `IMAGE_BEGIN trigger=mqtt`
2. `MQTT_IMAGE result=accepted`
3. `LIVE_BEGIN trigger=motion_handover`

**Concrete failure scenario** — JP follows the ordered verification instructions and interprets the actual sequence as a restoration failure.

**Confidence** — Confirmed by reading code.

**Suggested correction** — Reverse the first two events in the document.

### P3 — Deployment note contradicts the reported CAR flash

**Location** — `docs/car_testing/field_journal.md`, line 3646.

The new entry says “Not yet flashed,” while the review prompt reports that JP built and flashed this diff and confirmed operation in the car.

**Concrete failure scenario** — A later field review treats the change as undeployed and assigns subsequent rides to the wrong behavior cohort.

**Confidence** — Confirmed inconsistency between the document and the deployment report supplied in the review prompt. Device logs were not examined.

**Suggested correction** — Record the owner-reported CAR deployment, while retaining the first matching `compiled=` stamp as the log-verified boundary.

## Checks performed

1. **Null image topic safety** — Subscription short-circuits before calling `client.subscribe()` with a null pointer. Receive matching guards each topic before `strcmp()`. Main-task dispatch also checks the selected topic pointer. Configuration copies preserve the null value across reconnects. Diagnostics use fixed category names.

2. **HOME and CAR disablement** — Both edits are unconditional. The sole production call passing `true` to `requestLatestImage()` is commented out. The remaining Latest call uses the default `false`. Initialization and other assignments clear `motionTriggered`. The retained handover branch therefore has no reachable production path that arms it.

3. **Other behavior** — Live still calls `videoStreamStart()` with its default button trigger and retains the 60-second duration. Latest, Back, power and energy handling remain intact. Outbound motion publishing uses the separate `motionTopic` configuration.

4. **Restoration** — Restoring the subscription topic and callback call restores the prior automatic entry path. The instructions also cover reversing the source-contract assertion, updating the trigger documentation, selecting HOME/CAR, and deleting the stale generated sketch before rebuilding. The verification-order correction is described above.

5. **Log guidance** — The image subscription bit is set for a null topic, so successful connections still log `category=image qos=1 accepted=1 ack=unobserved`. The document correctly explains this misleading acceptance flag. Automatic image and handover events have no reachable production source in the reviewed configuration.

6. **Inverted assertion** — The assertion checks comment-stripped source, so the preserved commented call does not satisfy it. Its inversion is reasonable for this change.

## Validation

All 18 `tools/tests/*.cjs` files passed individually under Node.js `v22.22.3`.

`git diff --check` passed. Git emitted an LF-to-CRLF conversion warning for the field journal.

Validation was limited to static review and host-side tests. CAR operation is owner-reported in the prompt. No firmware build, flash, or hardware validation was performed during this review. No files were edited and no commit was created.


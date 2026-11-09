# Remote image push disabled

JP's decision, November 8, 2026. Applies to both the HOME and CAR builds.

## What changed

The module no longer reacts to camera detections. Before, Node-RED published `latest` on the
MQTT topic `esp32image`, and the module showed the still for 1 second and then started a
60 second Live feed.

Now the module does not subscribe to that topic, and the still-then-Live sequence never
starts on its own.

| Still works | Stopped |
| --- | --- |
| Live button (60 second feed) | Automatic still on camera detection |
| Latest and Back buttons | Automatic Live feed after that still |
| MQTT power and energy display | |
| The module's own motion publishing | |

The server and Node-RED were not changed. Node-RED still archives frames and still publishes
the topic; this module just no longer listens. Latest continues to show the newest frame.

## The code

Only two lines in `companion.ino` changed. Search for `remote_image_push_disabled` to find them.

1. In `setup()`, the `NetTopics netTopics` block passes `nullptr` instead of
   `MQTT_IMAGE_TOPIC`. The MQTT worker skips an empty topic and still treats the connection as
   successful.
2. In `callbackMqtt()`, the `requestLatestImage(true);` call is commented out. This is a second
   safeguard; without the subscription, that code is not reached.

Everything else was deliberately left in place, unused: the `MQTT_IMAGE_TOPIC` define, the
topic check in `callbackMqtt()`, and the still-to-Live handover in `src/image/image_fetcher.cpp`
(`motionTriggered`, `videoStreamStart("motion_handover")`).

## How to put it back

1. In `companion.ino`, in the `NetTopics netTopics` block, replace the `nullptr,` line with:

   ```cpp
       MQTT_IMAGE_TOPIC,
   ```

2. In `callbackMqtt()`, delete the `Remote image push disabled` comment line and uncomment:

   ```cpp
               requestLatestImage(true);
   ```

3. In `AGENTS.md`, restore the Triggers paragraph under "Live Video Feed":
   "An MQTT motion push shows the still for 1 second and then starts the same feed."
4. In `tools/tests/media_admission.test.cjs`, change the `assert.doesNotMatch(ino,/requestLatestImage\(true\)/)`
   check back to `assert.match` and remove its comment.
5. Delete `build/build_<profile>/sketch/companion.ino.cpp` (the stale build trap), then rebuild
   and flash. Check that `secrets.h` selects the module being flashed (HOME or CAR).

To confirm it works, trigger a camera detection and look for `IMAGE_BEGIN trigger=mqtt`,
then `MQTT_IMAGE result=accepted`, then `LIVE_BEGIN trigger=motion_handover` in the SD log.

## Reading logs from this firmware

- `MQTT_SUBSCRIBE category=image accepted=1` still appears at each connection, although nothing
  was subscribed. The worker counts an empty topic as a success. Ignore this line.
- `MQTT_IMAGE` records, `IMAGE_BEGIN trigger=mqtt` and `LIVE_BEGIN trigger=motion_handover`
  should no longer appear. If they do, the module is running older firmware.
- Field statistics will change: every Live feed now comes from a button press, so counts and
  rates are not directly comparable with earlier rides.

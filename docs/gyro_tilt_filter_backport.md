# Backport Note: Gyro-Assisted Inclinometer from companion_large

Written 2026-10-17, while the work is fresh, for when JP decides to improve companion's inclinometer
(backlog item 1, `docs/improvements_backlog.md`). Nothing is changed in companion yet.

companion_large (`../ESP32-S3-Touch-LCD-3.5/companion_large/`) replaced companion's two-angle
low-pass inclinometer with a gyro-assisted filter in its step S8c. Its full design, reviews and test
results are in `../ESP32-S3-Touch-LCD-3.5/doc/Companion_Large_S8c_Plan.md` (sections 3 and 10-11) and
`Companion_Large_S8_Plan.md` (sections 2, 10, 13: how companion's filter behaves, with numbers).

## 1. Why (measured on companion_large with companion's own filter)

- companion's angle is a low-pass of the **accelerometer only**: the gyro is integrated but never
  used. Its time constant comes from the forward g, and **a slope itself gives forward g**: above
  about 6° of pitch the filter runs at tau 6 s, above about 17° at tau 12 s, even parked. A 25° pitch
  took **35 s** to reach 95 %; roll about 7 s.
- The **turn freeze** can lock the roll: entered during a movement, it only exits when the lateral g
  drops under 0.07 g, so a board resting at 16° roll (0.27 g) stayed frozen at −3.4° for 32 s.
- The gyro bias is measured at the first upright moment, even while moving (34 °/s wrong seen).
- New filter on the same bench, same session: real tilts **95 % in 0.9-1.5 s** (about the hand
  movement itself), settled within 0.1-0.2°, slow tilts tracked within 0.6°, correct bias when
  started while moving. JP's feel test: "the new method is much better"; "the old is awful on the
  bench".

## 2. What to carry over

| Item | companion_large source | Notes for companion |
|------|------------------------|---------------------|
| The filter | `companion_large/src/imu/tilt_filter.{h,cpp}` | Self-contained (math, own bias, stale/re-seed, trust rule, quiet recovery); needs only `ROTATION_MATRIX` and `calibGetScaleFactor()` from `calibration.cpp`, both already in companion |
| Feeding it | `imu_module.cpp`, `updateImuData()`: `tiltFilterSample(micros(), acc, gyr)` on every fresh sample, `tiltFilterTick(micros())` at the top | companion reads in `runBackgroundTick()`; same place |
| Fresh-sample rule | `updateImuData()` | On companion_large's QMI8658 the aDA status bit missed every second sample; a fresh sample is a successful read whose accelerometer values changed. **Check companion's board**: count fresh samples per second first |
| **Gyro gain calibration** | `imuRunGyroGainCalibration()`, `imuApplyStoredGyroGains()` | **Essential.** companion_large's X gyro read 1.33 times the real rotation until the chip's own calibration (SensorLib `qmi.calibration()`, "Calibration On Demand", board still) was run: then 1.03. Run at the start of the gravity calibration step, gains saved in NVS (`imuCod`) and re-applied at boot with `writeCalibration()` (the chip forgets them at reset). It blocks up to about 4.6 s: pause the loop watchdog if companion has one. **Measure companion's gain first** (section 4) |
| Calibration hooks | `src/calibration/calibration_ui.cpp` | Gyro calibration before the gravity sampling; `tiltFilterReseed()` after every frame change (gravity and forward steps, saved or not) |
| Display | `companion_large.ino`, `updateInclinometerDisplay(labels, images)` | Images 10 Hz, digits 2 Hz (JP: fast digits are unreadable); `--.-` while not valid. companion's AMOLED/QSPI redraw cost differs: measure |
| Removal | S8c-2 | companion's `computeFusedAngles()`, `updateInclinometerWithFreeze()`, `updateInclinometer()` and their state; **keep** motion detection, `acc_inertial` (G-meter), calibration |

LVGL 8 differences for companion: `lv_img_set_angle()` instead of `lv_image_set_rotation()` (same
tenth-of-degree units), `lv_scr_act()`, `USBSerial`, `i2c_mutex` instead of `boardI2cLock()`.

## 3. Tuned parameters (PC replays with synthetic car forces, then JP's bench tests)

`TiltParams` defaults: correction time constant 5 s, at most 0.2 °/s; full trust under 1° of
disagreement between gyro prediction and accelerometer, none over 3°; magnitude trust 0.03-0.10 g;
hold 0.5 s; recovery after 40 s of rejection; **turn-aware trust** (no trust above 4 °/s of rotation
about the vertical, full below 1.5 °/s). Still window for the bias: 2 s, not while turning more than
1 °/s about the vertical (a steady curve otherwise looks like bias). **Quiet recovery:** after tilt
rotations above 60 °/s (never in a car), once quiet for 1 s, fast correction (0.5 s, 5 °/s) until the
disagreement is under 0.5°.

Synthetic car results on a still recording: braking 0.3-0.5 g, acceleration 0.1-0.2 g up to 15 s,
curves 0.05-0.3 g up to 30 s: all **0.3° or less**. Known limits: a steady force can never be told from
a tilt without the car's speed (the full fix uses speed, for example OBD from evobd2); real body pitch
when braking (nose dive) is shown; a violent jolt (over 1.5 g) can show 2-4° for about 2 s.

## 4. How to backport safely (suggested order)

1. **Measure companion's board first**, with companion_large's tools: the fresh-sample rate, and a
   raw recording (`imu raw`) of a slow 20° pitch and roll tilt to get the gyro gain per axis
   (`ESP32-S3-Touch-LCD-3.5/doc/logs/s8c1/raw_axis.py`). Expect a gain error; the chip calibration
   fixes it.
2. Add the filter beside companion's (as companion_large's S8c-1, selectable), compare with the same
   bench tests (book tilts, push and pull, feel test), then remove the old one.
3. PC replay: `ESP32-S3-Touch-LCD-3.5/tools/tilt_replay/` (`replay.py rec.txt --parity` checks the C
   and Python versions agree, `--scenarios` adds synthetic car forces). Keep `tilt_filter.py` identical
   to the C code.
4. Car test, then decide.

## 5. Open points (from companion_large)

- **IMU gaps during screen redraws:** companion_large's two rotating car images cost about 60 ms per
  frame; gyro rotation during a gap is not measured. Harmless for car-like motion, large for violent
  hand rocking (covered by the quiet recovery). A separate IMU task or the chip's FIFO would remove it;
  companion_large decides at its G-meter step (S9) with measurements. companion's display is
  different: measure its gaps (`[IMU]` longest gap) before deciding.
- MQTT publishing of the new angles: not done in companion_large (D-S8-2).

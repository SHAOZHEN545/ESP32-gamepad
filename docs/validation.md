# Validation log

## Verified baseline — 2026-09-13

- Commit: `948c4c2`
- ESP-IDF: 5.0.1
- Result: clean build, flash, and boot passed.
- Nintendo Switch: initial connection required **Controllers → Change Grip/Order**;
  pairing then succeeded and the device operated as a Pro Controller.
- PC: powering/resetting while holding the mode-selection button started XInput;
  the controller connected and passed Steam input testing.

## Refactored firmware — 2026-09-13 to 2026-09-26

- Build: `apps/controller/build/esp32-gamepad-controller.bin`
- Flash port: `COM7`
- Flash result: passed with manual BOOT/download and EN/RESET operation.
- Nintendo Switch: connected successfully as a Pro Controller.
- Input result: all tested Switch controller buttons operated normally.
- XInput mode: revalidated on PC on 2026-09-26. B-held startup connected in
  XInput mode, and normal gameplay was confirmed in *Split Fiction*.

## Refactoring acceptance check

Use this list after structural changes:

- [x] Clean build succeeds with ESP-IDF 5.0.1 (2026-09-13, refactored
  `apps/controller`, `esp32-gamepad-controller.bin`).
- [x] Firmware flashes after manually entering download mode (`COM7`, 2026-09-13).
- [ ] Serial log reports successful startup without repeated errors.
- [x] Default boot pairs/reconnects as a Switch Pro Controller (2026-09-13).
- [x] B-held boot pairs/reconnects as an XInput controller (2026-09-26).
- [ ] A-held boot disables CH9350 mouse input.
- [x] D-pad and A/B/X/Y are correct in both modes.
- [ ] L/R, ZL/ZR, Start/Select, Home/Capture, and stick clicks are correct.
- [x] Both physical analog sticks move in the expected direction in both modes.
- [ ] ZR enables CH9350 aim when mouse input is enabled: native gyro in Switch
  mode (after the game enables IMU), and right-stick control in XInput mode.

Record the tested commit, SDK version, board wiring revision, and any failures below
before starting behavior changes.

## CH9350-to-Switch-gyro preliminary hardware test — 2026-09-26

- User reports Switch mouse gyro aiming felt smooth, but both horizontal and
  vertical directions were reversed and the 160 raw-count sensitivity was too
  high. This was a brief qualitative test, not a full control check.
- The exact flashed build and port were not independently captured. Mouse
  right-button ZR, touch-pedal ZR, and XInput behavior were not specifically
  reported in this test.

## CH9350 gyro adjustment — user Switch test, 2026-09-26

- Build: passed `scripts/build-controller.ps1 -Clean` with ESP-IDF 5.0.1,
  target ESP32, on 2026-09-26. Output:
  `apps/controller/build/esp32-gamepad-controller.bin`.
- Calibration: both gyro axis signs flipped; `BOARD_MOUSE_GYRO_RAW_PER_DELTA`
  reduced from 160 to 80. The adjusted firmware passed another clean build on
  ESP-IDF 5.0.1 / ESP32 on 2026-09-26.
- User reports the adjusted firmware feels smooth on Switch, both directions
  are now correct, and overall sensitivity is closer to the desired value.
  Horizontal screen aiming still feels faster than vertical aiming, described
  as an elliptical response. No measured horizontal/vertical ratio yet.
- Exact flashed build, port, and BOOT/EN sequence were not independently
  captured by the assistant.
- The firmware applies the same raw multiplier (80) to mouse X and Y, so the
  perceived axis difference is not an intentional per-axis gain in the current
  mouse mapping. In-game processing and unimplemented IMU calibration remain
  possible contributors; the cause is not verified.

### Checks still pending

- Confirm flash port `COM7` if another test build is flashed; enter download
  mode manually with BOOT/download and EN/RESET.
- Switch: connect as a Pro Controller, open a game that enables native gyro,
  hold mouse right button to draw a bow, and verify rightward mouse movement
  yaws right and upward movement pitches up. Release the mouse button to fire
  and verify aim stops. Repeat with the original ZR touch pedal, then confirm
  either source can hold ZR independently. Verify the physical right stick still
  works while both ZR sources are released.
- XInput: B-held startup, then verify ZR-held CH9350 right-stick aiming is
  unchanged and the physical right stick works with ZR released.
- Mouse right-button ZR, touch-pedal ZR, and XInput behavior have not yet been
  individually reported for this adjusted firmware.

## Vertical aim tracking report and split-axis calibration — 2026-09-26

- User reports that, while drawing a bow in *Tears of the Kingdom*, tracing a
  vertical pillar with the mouse sometimes makes the crosshair twitch briefly
  left or right and then return. Horizontal tracing in the game is easier to
  keep straight, but is not perfectly straight either; vertical mouse movement
  with an ordinary PC cursor is fairly straight. The source of the Switch-only
  twitch has not been measured, and both axes could be affected differently.
- User also reports horizontal aim is somewhat too fast and vertical aim too
  slow. The next firmware changes only the Switch mouse-to-gyro multipliers:
  yaw 80 to 72 (-10%), pitch 80 to 96 (+20%). XInput mapping is unchanged.
- The split-axis firmware passed `scripts/build-controller.ps1 -Clean` with
  ESP-IDF 5.0.1 for ESP32 on 2026-09-26. Output:
  `apps/controller/build/esp32-gamepad-controller.bin`. It has not been
  flashed or physically retested yet.
- Code inspection found no direct Y-to-yaw mixing. Possible independent
  horizontal inputs include small CH9350 X deltas and the physical right stick,
  which remains active while gyro aiming. Reader/report timing may add jitter
  but cannot by itself create yaw from zero X input. These are hypotheses, not
  hardware diagnoses. Re-test on Switch is pending for the new gains.

## User follow-up on line tracking and sensitivity — 2026-09-26

- After comparing straight-line mouse movement in GTA V on a regular PC, the
  user found that their own vertical and horizontal tracing is not perfectly
  straight there either. The small Switch wobble is currently acceptable in
  play, so no jitter-filtering or sampling change is planned unless it becomes
  disruptive. The exact cause of any remaining wobble has not been measured.
- The user changed the Switch mouse-gyro gains again to yaw 55 and pitch 150
  and reports that this feels more comfortable. These are the current source
  values. The exact flashed build and test sequence were not recorded; a clean
  build from the previous 72/96 source does not validate these newer values.

## Erratic TOTK aim and XInput "connected, no input" fixes — 2026-12-04

### Reports that prompted this change

- Switch: mouse-gyro bow aiming in *Tears of the Kingdom* became erratic and
  lagged the mouse. Inverting gyro on the Switch did not help. The flashed
  build at the time was not identified. The newest local build before this
  change was `00afc2b-dirty` (yaw 40 / pitch 150).
- XInput: sometimes the PC showed the controller as connected, but Steam saw
  no input until the PC pairing was removed and redone. Repository history
  shows no earlier fix for this; it has simply not recurred lately.

### Shared-library changes and why

These are under `cores/` and `utilities/`, so they affect every app in this
checkout. Both Switch and XInput must be retested.

- `cores/switch/core_switch_comms.c`: the handler for console output reports
  now returns immediately for everything except `0x01` sub-commands. Before,
  every `0x10` rumble packet cleared the shared report buffer, advanced the
  report timer, and ran the analog callback. That callback drained the
  CH9350 delta, and the next `0x30` report overwrote the result, so motion
  was lost while a game vibrated (as when drawing a bow). This is the leading
  hypothesis for the erratic aim, not yet confirmed on hardware.
- `cores/switch/core_switch_reports.c`: the `0x30` task builds its report in
  its own buffer (sub-command replies, built in the Bluetooth task, could
  preempt it mid-build), advances the timer atomically, and uses
  `vTaskDelayUntil` for a steady 10 ms cadence. The report contents and rate
  are otherwise unchanged.
- `cores/switch/core_switch_imu.c/.h`: new `ns_imu_register_sample_callback()`.
  The `0x30` task calls it once per sent report, so each mouse delta reaches
  exactly one report.
- `cores/switch/core_switch_controller.c`: `0x30` task stack 2048 → 3072 bytes
  for margin.
- `cores/core_bt_xinput.c`:
  - The send loop computed `8 / portTICK_PERIOD_MS` = 0 at the 100 Hz tick and
    spun, sending a notification on every change. It is now paced at one
    report per tick (10 ms) and resends the current state every 100 ms.
  - After encryption it re-enables the input report's notification
    subscription (CCCD), unless the host already wrote it on that connection.
    ESP-IDF 5.0.1 keeps that subscription in RAM only and refuses to send
    input without it, while a bonded host may not rewrite it on reconnect.
    This is the leading hypothesis for "connected, no input", not yet
    confirmed on hardware.
  - It requests a 7.5–15 ms connection interval and logs the result. It also
    explains authentication failures in the log.
- `utilities/util_bt_hid.c/.h`: optional `ble_gatts_cb` in
  `util_bt_app_params_s` (NULL keeps the previous handler), so XInput can
  observe GATT events.

### App-only changes

- `controller_input.c`: mouse-to-gyro moved into the Switch IMU callback. The
  analog callback no longer consumes mouse motion while IMU input is on.
- `mouse_input.c`: the CH9350 reader blocks on UART data instead of polling
  once per 10 ms tick, with RX thresholds of 7 bytes / 3 symbols.
- `button_expander.c`: a failed TCA9555 read keeps the last state and logs,
  instead of aborting and rebooting the board. The read timeout is 20 ms
  instead of 1 s.
- `board_config.h`: new `BOARD_MOUSE_GYRO_ACCEL_Z_RAW` (default 0, unchanged
  behavior) for a later gravity experiment.

Deliberately not changed: the stick-calibration typos in
`ns_controller_applycalibration()`. The right stick reads the same calibration
bytes, and its `0x80` center offset in `analog_sticks.c` was tuned around the
current values, so fixing them needs its own stick test. Also unchanged: the
FreeRTOS tick (100 Hz), the button scan loop, and the Switch pairing loop.

### Build

- `scripts/build-controller.ps1 -Clean` passed with ESP-IDF 5.0.1 for ESP32 on
  2026-12-04. Output: `apps/controller/build/esp32-gamepad-controller.bin`,
  app version `6afaeca-dirty`, compile time `Dec 4 2026 23:52:32`. Not flashed
  and not tested on hardware yet.

### Hardware checks pending

Confirm the boot log shows `App version: 6afaeca-dirty` and
`Compile time: Dec  4 2026 23:52:32` (or a later rebuild of this source).

Switch (default boot):

- [ ] Pairs and reconnects as a Pro Controller. Buttons and both sticks work.
- [ ] TOTK: draw the bow with mouse right button. The aim follows the mouse
  smoothly in both axes, with vibration on.
- [ ] Same with ZR touch pedal. Release fires and stops aiming.
- [ ] Sensitivity: motion is no longer lost, so aim may feel faster than with
  the same 40 / 150 gains before. Retune if needed.
- [ ] If aim is still erratic, try Switch vibration off, then
  `BOARD_MOUSE_GYRO_ACCEL_Z_RAW` = 4096 (and -4096), and note which helped.

XInput (B-held boot):

- [ ] Connects to the PC; Steam controller test shows all inputs.
- [ ] Power-cycle the controller several times with the PC left on. Each time
  it reconnects with working input, without removing the pairing. Serial log
  shows `Re-enabled input notifications` or `Host wrote input notifications`.
- [ ] Note the `Connection params:` log line (negotiated interval).
- [ ] Sticks, triggers, and ZR-pedal mouse aim respond without noticeable
  lag; released sticks return to center.

### User hardware test — 2026-12-05

- The user flashed the 2026-12-04 build. The boot-log version line was not
  reported to the assistant.
- Switch, *Tears of the Kingdom*: bow aiming with the mouse is now very good,
  close to mouse aiming in PC games. Occasional small jitter is still
  noticeable but does not stop the build from being usable. Gains unchanged
  (yaw 40 / pitch 150). Vibration setting, ZR-pedal aiming, and other Switch
  inputs were not specifically reported.
- XInput: the user tried connecting once or twice with no problem. Repeated
  power-cycle reconnects, the `Connection params:` log, and stick/trigger
  latency were not specifically checked. Whether the "connected, no input"
  fix works is not yet established; it was intermittent before.
- Open items: the remaining small aim jitter (cause not measured), and
  longer-term XInput reconnect testing. The unchecked boxes above remain
  pending.

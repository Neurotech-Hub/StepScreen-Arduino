# Bridge

Height controller for the bridge on a StepScreen board (Feather M0 Adalogger, TMC2209, 128x64 OLED). USB serial is the control that experiment scripts should use. The screen is a local control for the bench, built the same way as SyringePump and Treadmill, and can be compiled out.

Travel is `0..19000` full steps. `19000` is 100%. Positive steps raise the bridge. The position lives in software and is cleared by power-off or a failed home, so run `cal` before the first move. The driver turns off after every move. The lead screw holds the height.

## Magnet sensor

J7 is the 3-pin AUX header:

| J7 pin | Connect |
| --- | --- |
| 1 | 3.3V |
| 2 | Sensor signal |
| 3 | GND |

Pin 2 goes through a 1k resistor to `A5` (`PIN_AUX_IN`). A 100k pull-down holds the line LOW when nothing drives it. The firmware uses `INPUT` with no internal pull-up.

Use one of these:

- A **3.3V push-pull** hall switch (for example a DRV5032 push-pull variant). VCC to pin 1, OUT to pin 2, GND to pin 3.
- A **reed switch** between pin 1 and pin 2. Closed reads HIGH.

Open-drain / open-collector sensors will not work: nothing pulls the line up. 5V-only parts such as the A3144 will not work either.

The installed sensor pulls the pin LOW when the magnet is near (`BRIDGE_MAG_ACTIVE_LEVEL`). The screen shows `Mag ON` when the magnet is near and `Mag OFF` when it is not. Homing treats that LOW as the home side. `mag` and the `Initial MAG_SENSOR state` line print the **raw pin**, so `0` means the magnet is near.

If a later sensor drives the pin HIGH at the magnet, set `BRIDGE_MAG_ACTIVE_LEVEL` to `HIGH` before the includes. `mag` still prints the raw pin.

## Serial protocol (115200)

Newline-terminated. Names are case-insensitive. A move does not block the port.

| Command | Behavior |
| --- | --- |
| `cal` | Home on the magnet. Required after power-up. |
| `p0`..`p100` | Move to that percent of 19000 full steps. |
| `steps <n>` | Move `n` full steps. Positive is up. Replaces the old `0:<steps>` and `1:<steps>` commands. |
| `mag` | Print `MAG_SENSOR state: 0/1` every 200 ms. The next line exits and is not run. |
| `stop` | Halt immediately, drop any queued lines, and print the position if still calibrated. |
| `status` | `status pos= pct= cal= mag= pwr= busy=` |
| `pos` | `Current position: N`, or `uncalibrated`. |
| `help` | Command list. |

`steps` and `p` refuse a target outside `0..19000` with the old warning (`Movement would go below 0` / `exceed top limit`) and do not move. They also refuse to move before `cal`.

While a move or `cal` is running, further lines except `stop` wait in a 4-deep queue and run after `Movement complete...` or the calibration result. A full queue prints `error: command queue full`.

`cal` replies with the old text (`Starting calibration routine...`, `Moving up to find sensor...`, `Found sensor, moving down to calibrate...`, `Calibration successful!`). `Final position: 0` is the coordinate that was just stored. The old sketch printed the downward travel count on that line and then stored 0.

A serial move switches the screen to Home, shows `USB` in the info bar, and ignores the encoder and buttons until it finishes.

## Homing

1. If the magnet is already near, move **up** at most **6000** full steps until it is not. Give up if it never leaves.
2. Move **down** at most **19000** full steps until the magnet is near again. That step is position 0.

The sensor is read on every step, not once per 200-step chunk. Homing runs at `BRIDGE_CAL_SPEED_FULL_SPS` (default 400 full steps/s) so the stop point repeats. A failed or aborted home clears calibration, because the bridge has moved and the old coordinate is no longer true.

## Screen

On boot the plates start flat on the dome, then the dome rises and the plates rotate up from the rollers, then the title `Bridge v3`. Any button skips it.

| Screen | Controls |
| --- | --- |
| **Home** | The rig from the side: a line along the bottom, a roller at each end, and two plates resting on the center dome. At 0% the plates are flat and the dome is a small cap on the stem. The picture follows the height percent set with the encoder: as that percent increases the dome rises and each plate rotates up from its roller. Under the picture: target percent, position, magnet, and status (`READY`, `MOVING`, `NO CAL`, `No 12V`, `CAL`). The encoder sets the height percent and, after `cal`, drives the bridge to that height. **Cal** opens homing, **Jog** opens jog (needs a home and 12V), **Go** moves to the target. **Go** reads **XXX** until the bridge is homed and 12V is present, and **Stop** while a local move is running. |
| **Cal** | Phase (`Ready`, `Seek up`, `Seek down`, `Done`, `FAIL`), steps traveled, live magnet. **Go** / **Rtry** starts. **Back** aborts and returns Home. |
| **Jog** | Each encoder detent moves 10, 100, or 1000 full steps, clamped to the travel. **Sel** cycles the step size (the label shows the size). **Stop** halts. **Back** returns Home. |

The green LED is on while the motor is moving. The red LED blinks when 12V is missing or the bridge still needs `cal`. The screen shows `No 12V` or `Need cal` for whichever condition is active. Missing 12V is shown first.

`USB` in the info bar means a serial command arrived in the last two seconds, or a serial move is still running.

Compile with `-DBRIDGE_LOCAL_CONTROL=0` (or `#define` it before the includes) for a status-only screen. The gauge and status still update. Buttons and the encoder do not move the bridge.

## Settings

Override any of these before the `#include` lines.

| Define | Default | Meaning |
| --- | --- | --- |
| `BRIDGE_MICROSTEPS` | 8 | TMC2209 microsteps. Serial numbers stay in full steps. |
| `BRIDGE_TOP_FULL_STEPS` | 19000 | Top of travel. This height is 100%. |
| `BRIDGE_CAL_UP_FULL_STEPS` | 6000 | Max upward search when the magnet is already near. |
| `BRIDGE_SPEED_FULL_SPS` | 1000 | Travel speed in full steps/s. |
| `BRIDGE_ACCEL_FULL_SPS2` | 800 | Acceleration in full steps/s². |
| `BRIDGE_CAL_SPEED_FULL_SPS` | 400 | Homing speed. |
| `BRIDGE_DIR_SIGN` | 1 | Set to `-1` if up and down are swapped. |
| `BRIDGE_MAG_ACTIVE_LEVEL` | `LOW` | Pin level that means the magnet is near. |
| `BRIDGE_HOLD_AFTER_MOVE` | 0 | Set to `1` to keep the driver energized after a move. |
| `BRIDGE_LOCAL_CONTROL` | 1 | Set to `0` for status-only. |
| `STEPSCREEN_TMC2209_RUN_CURRENT_MA` | 600 | Run current. |
| `STEPSCREEN_TMC2209_SPREADCYCLE` | 0 | Set to `1` if the motor stalls at full speed. |

The step timer is 16-bit. At 1/8 microstep, speeds below about 50 full steps/s are raised to the slowest period the timer can hold.

## Bring-up

1. `mag` — the number changes as the magnet passes the sensor. `1` is HIGH on J7.
2. `steps 200` will fail until `cal`. After a temporary check of direction, set `BRIDGE_DIR_SIGN` if up and down are swapped. Confirm direction with a short move only once homed, or watch the first `cal`: it must move up when the magnet is already near.
3. `cal`
4. `p50`, then `p0`
5. `stop` during a `p100`
6. If the motor still stalls or chatters, lower `BRIDGE_SPEED_FULL_SPS` toward the homing speed, or raise `STEPSCREEN_TMC2209_RUN_CURRENT_MA`. Wiring is unlikely if `cal` runs smoothly.

Board: Adafruit Feather M0 Adalogger (or compatible). Motor UART is D0/D1, STEP is D5, DIR is D6, ~EN is D9.

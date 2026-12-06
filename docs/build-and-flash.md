# Build and flash

## Known-good environment

- Target: ESP32
- ESP-IDF: 5.0.1
- Baseline commit: `948c4c2`
- Project directory: `apps/controller`

Use an **ESP-IDF 5.0 PowerShell** so that `idf.py`, Python, CMake, Ninja, and the
ESP32 toolchain are already on `PATH`.

## Build (usual case)

From the repository root, run this after changing code or calibration values:

```powershell
cd C:\ESP32-gamepad-project-files\ESP32-gamepad
.\scripts\build-controller.ps1
```

This runs `idf.py build` in `apps/controller` and reuses the existing build
directory. The firmware output is
`apps/controller/build/esp32-gamepad-controller.bin`. Building does not flash
the ESP32; use the flash step below when you want to test the new firmware.

## Clean build (only when needed)

From the repository root:

```powershell
cd C:\ESP32-gamepad-project-files\ESP32-gamepad
.\scripts\build-controller.ps1 -Clean
```

`-Clean` runs `idf.py fullclean` before `idf.py build`. Use it when the build
cache is stale, after changing the ESP-IDF configuration, or when diagnosing
a build problem. A normal code or sensitivity change does not require it.

The equivalent direct commands are:

```powershell
cd C:\ESP32-gamepad-project-files\ESP32-gamepad\apps\controller
idf.py fullclean
idf.py build
```

On the first build after moving the project, a new `build` directory is expected.
Do not reuse the old `examples/Combo-NS-XBox/build` cache because it contains the
old absolute path.

## Check which firmware is on the board

Flashing is not needed for this. In an ESP-IDF 5.0 PowerShell, run:

```powershell
cd C:\ESP32-gamepad-project-files\ESP32-gamepad\apps\controller
idf.py -p COM7 monitor
```

Press **EN/RESET** once (not BOOT). Near the top of the boot log, the
`App version:` line shows the git commit the firmware was built from (with
`-dirty` if there were uncommitted changes), and `Compile time:` shows when.
Press `Ctrl+]` to exit. Resetting the board briefly disconnects it from the
console or PC.

## Find the serial port

Connect the ESP32 and check **Device Manager → Ports (COM & LPT)**. Note the port
that appears, such as `COM5`.

You can also list likely serial devices in PowerShell:

```powershell
Get-CimInstance Win32_SerialPort | Select-Object DeviceID, Name
```

## Flash and monitor

Run this from the repository root, replacing `COM5` with the actual port shown
by Device Manager (for example, `COM7`):

```powershell
.\scripts\flash-controller.ps1 -Port COM5
```

`-Port` is the script's port parameter; PowerShell parameter names are
case-insensitive, so `-port` also works. `COM5` is only an example, not a
fixed value. Use the port your ESP32 currently has.

This board does not enter the ESP32 download bootloader automatically. Start the
flash command, then use the board buttons when the terminal shows `Connecting...`:

1. Hold the **BOOT/download** button.
2. Press and release **EN/RESET** while continuing to hold BOOT.
3. Release BOOT after erasing or writing begins.

If this board labels those two buttons differently, use the pair that previously
worked for the verified baseline. This physical action cannot be automated by the
computer.

The script starts the serial monitor after flashing. Press `Ctrl+]` to exit it.

## Switch test

Power or reset the controller without holding A or B. If Switch does not reconnect,
open **Controllers → Change Grip/Order** and put the controller through pairing
there. Test every button, both sticks, ZL/ZR, Home, Capture, and the CH9350
mouse right button as an alternate ZR. In a game with native gyro aiming,
compare aiming while holding mouse right button versus the ZR touch pedal.

## XInput test

Power or reset the controller while holding B, then release B after startup. Pair
it with the PC and test it with Steam's controller input test.

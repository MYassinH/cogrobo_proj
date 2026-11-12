# Touch X connection and local software

Checked on Ubuntu 22.04.5 LTS, 9 November 2026.

The PC detected a 3D Systems Touch X over USB (`2988:0303`) and created
`/dev/ttyACM0` using the built-in `cdc_acm` kernel driver. The official setup
utility identified device serial **190272029**, firmware **V01.00.09.37**.
The USB descriptor serial `00000000050C` is a separate identifier.

## Installed in this directory

- Official Touch driver **2022-04-04**, including `Touch_Setup`,
  `Touch_Diagnostic`, and `libPhantomIOLib42.so`.
- Official OpenHaptics Developer Edition **3.4-0**, including headers,
  libraries, documentation, and examples.
- Ubuntu Jammy runtime packages `libncurses5` and `libtinfo5`, extracted
  locally so the SDK can load without a system-wide package installation.
- A saved **Touch X / USB / Default Device** configuration under `state/config`.
- `check_input`, a sensor test that explicitly disables force output. It
  runs a continuous SDK scheduler callback and reports position, gimbal
  angles, button bits, calibration state, and communication errors.

No system-wide installation was performed. Your account was already a member
of `dialout`, with permission to open the serial device. The downloaded driver
is the version tested here; it is not claimed to be the latest vendor release.

## Commands

Run these from `/home/myassin/cogrobo_proj`:

```bash
bash touch_x/run.sh setup
bash touch_x/run.sh diagnostic
bash touch_x/run.sh check 30
bash touch_x/run.sh check 30 --no-calibration
```

Close other Touch applications before running a test. `diagnostic` opens the
vendor utility, whose motor and force tests are separate from the force-disabled
input checker. Test logs are saved under `touch_x/logs/`.

The commands above use the original 2022 driver. The 2023 vendor diagnostic
executable cannot launch against this Ubuntu Qt installation because it
requires a missing `_ZdlPvm@Qt_5` symbol. The 2022 diagnostic executable
resolves against the 2023 device library, providing a way to test that newer
library with a vendor GUI. After reconnecting and power-cycling the device,
run this **before** the custom checker:

```bash
source touch_x/env.sh
export LD_LIBRARY_PATH="$TOUCH_X_ROOT/vendor/TouchDriver_2023_11_15/usr/lib:$LD_LIBRARY_PATH"
"$TOUCH_X_ROOT/vendor/TouchDriver2022_04_04/bin/Touch_Diagnostic"
```

This loads the newer device library only in that terminal; it does not install
it system-wide. Keep other Touch applications closed. This GUI/library pairing
launches. On a fresh connection it initialized the device, then its Read
Encoders page reported a communication error. See the result below.

To build the input checker again:

```bash
bash touch_x/run.sh build
```

To use the locally installed libraries in another terminal:

```bash
source /home/myassin/cogrobo_proj/touch_x/env.sh
```

## Findings and remaining checks

The SDK received changing position and gimbal readings and a stylus button bit
(`1`). However, the test sessions encountered `HD_COMM_ERROR` (`0x302`, internal
`-28`) after a few seconds. A subsequent initialization could fail with
`HD_CONFIG_ERROR` (`0x303`, internal `-30`) until the device was power-cycled.
Changing the USB port restored detection but did not eliminate the timeout.
A fresh administrator-level test also failed. The vendor's `Touch_Diagnostic`
utility independently reported **"Selected Device cannot be initialized !"**
after the timeout. Because it was run after the checker had already lost
communication, it is not a clean independent test of the vendor application.

### Driver and Ubuntu comparison (9 November 2026)

The host is Ubuntu 22.04.5 with kernel `6.8.0-138-generic`. The original
`2022-04-04` driver produced `HD_COMM_ERROR` after 5.4 seconds, and after a
power cycle after 16.3 seconds. We then loaded the vendor's newer Linux
`2023-11-15` driver library **only for the input checker**, without changing
the installed system or saved device configuration. It initialized Touch X
and read sensors, but produced the same `HD_COMM_ERROR` after 6.4 seconds.
The 2023 test is in `logs/input_2023_driver_20261109T152844Z.log`.
Both comparisons used the original checker, which queried calibration on every
servo frame. The vendor recommends querying calibration intermittently; this
could be a common test factor, though the call appears to use cached state.
The checker now queries about once per second and supports
`--no-calibration` for a cleaner connection test. This revision has been
built. After a fresh reconnect, a run with the 2023 library and calibration
polling disabled still returned `HD_COMM_ERROR` after 1.24 seconds; see
`logs/input_2023_no_cal_20261109T154245Z.log`. The USB device remained
enumerated, with no matching kernel disconnect. Calibration polling did not
cause that failure.

On a subsequent fresh USB connection, the vendor diagnostic GUI with the 2023
device library was the **first** Touch application run. It initially displayed
"Selected Device initialized !" with a green servoloop indicator. Its Read
Encoders page then displayed "Communication Error: Check the Device connection
and Setup." See `docs/vendor_2023_fresh_failure.png`. The kernel logged no USB
reset or disconnect during the diagnostic. This independently reproduces the
communication failure outside the custom checker.

The user reports that the same Touch X, USB cable, and power supply worked on
a Windows PC. This shifts suspicion toward this Ubuntu host: its Linux vendor
stack, USB controller/ports, or kernel USB path. The working Windows test does
not distinguish among those host factors. Both Linux ports tested so far
(`3-1` and `3-11`) are on the same Intel xHCI controller (`00:14.0`, USB bus
03). A connection through the laptop's separate Thunderbolt USB controller
(`00:0d.0`, USB bus 01) would be a more meaningful port comparison if a suitable
USB-C adapter or hub is available; confirm the bus with `lsusb -t`.

All required shared libraries resolved with `env.sh`. The account has
`dialout` access to `/dev/ttyACM0`. The device remained enumerated as
`2988:0303`, and the kernel logged no USB disconnect or reset during the
2023-driver failure. ModemManager was not running and no competing Touch
application was open during that test. The SDK reported a communication error,
not its distinct servo timer error. Replacing the old driver library alone did
not fix the timeout. The vendor diagnostic now also fails on a fresh connection,
making the custom checker an unlikely cause. The next useful comparison is a
different USB controller path on this Ubuntu host, or the same unit on another
Linux host. No force-output test was run.

The vendor's [OpenHaptics requirements](https://www.3dsystems.com/haptics-devices/openhaptics)
list Ubuntu 20 or greater and Touch driver 2022.8.1 or newer, while its
[Touch X product page](https://www.3dsystems.com/haptics-devices/touch-x)
currently lists Ubuntu 24.04. Treat this as conflicting vendor guidance,
not evidence that Ubuntu 22.04 caused this particular timeout.

The original port also logged USB disconnects and descriptor error `-71` during
reconnection. These events alone do not establish the cause of the SDK timeout;
the device remained enumerated on the new port during a later SDK failure.
USB power management was already set to `on`, with runtime status `active`
and zero runtime suspended time, so autosuspend was not observed.

Calibration was reported as `HD_CALIBRATION_NEEDS_MANUAL_INPUT` (`0x5002`)
while live data was available. A calibration status reported after communication
failure is not evidence that calibration succeeded. Both buttons and force
feedback still require a successful test; the input checker never enables forces.

The vendor's HID Touch X guide describes moving the arm slowly through its
comfortable range left/right, up/down, and toward/away from the base. This
unit is the USB serial variant, so follow the diagnostic calibration view's
prompts for this device. Do not force the mechanical stops.

If communication stops, close the utility, disconnect USB and power, reconnect
power and then USB, and try the official diagnostic utility. A different USB
data cable is the next hardware comparison if a fresh test still times out.

## Download sources

- [Official Touch driver archive](https://s3.amazonaws.com/dl.3dsystems.com/binaries/Sensable/Linux/TouchDriver2022_04_04.tgz)
- [Official newer Linux Touch driver archive](https://s3.amazonaws.com/dl.3dsystems.com/binaries/Sensable/Linux/TouchDriver_2023_11_15.tgz)
- [Official OpenHaptics SDK archive](https://s3.amazonaws.com/dl.3dsystems.com/binaries/support/downloads/KB+Files/Open+Haptics/openhaptics_3.4-0-developer-edition-amd64.tar.gz)
- [Official Linux installation instructions](https://s3.amazonaws.com/dl.3dsystems.com/binaries/Sensable/Linux/Installation+Instructions.pdf)
- [Official Touch and Touch X USB user guide](https://s3.amazonaws.com/dl.3dsystems.com/binaries/Sensable/UserGuide/Touch%20%26%20TouchX%20User_Guide_USB.pdf)
- [Official Touch X HID quick-start and calibration guide (different USB variant)](https://s3.amazonaws.com/dl.3dsystems.com/binaries/Sensable/UserGuide/Touch-X_QSG_HID.pdf)

Ubuntu runtime archives were downloaded using `apt-get download` from the
configured Ubuntu Jammy repositories. Download sizes and SHA-256 hashes are
recorded in `downloads/manifest.json`.

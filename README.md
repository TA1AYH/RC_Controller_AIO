# RC Controller AIO PPM/PCM BLE joystick

This ESP32-C3 firmware decodes the trainer output of a compatible transmitter
connected to GPIO4 and sends the channels to a computer as a BLE HID joystick.
The physical Button 4 / GPIO5 selector input uses `INPUT_PULLUP`: ON (GPIO5 LOW)
selects PCM, while OFF (GPIO5 HIGH) selects PPM. Match this selector with the
transmitter protocol setting in the menu. The selector is not sent as HID
Button 4; the other three physical buttons remain HID Buttons 1–3. PPM maps
CH1–CH7 to X, Y, Z, Rx, Ry, Rz, and Slider 1. PCM uses the eight-channel mapping
and calibration in the existing PCM project.

## Project files

- `platformio.ini` — PlatformIO, ESP32-C3, BLE HID v0.8.0, and NimBLE-Arduino 2.6.0 dependencies
- `src/main.cpp` — PPM/PCM selection, BLE HID joystick, three HID buttons, buzzer status notifications, and battery measurement
- `src/pcm_decoder.h` — PCM1024 frame, symbol, and ECC decoding

## Axis and pin mapping

PPM inputs map to these HID usages:

| Input | HID control |
|---|---|
| PPM 1 | X |
| PPM 2 | Y |
| PPM 3 | Z |
| PPM 4 | Rx |
| PPM 5 | Ry |
| PPM 6 | Rz |
| PPM 7 | Slider 1 |

The generic HID report enables eight axes. In PPM mode, the eighth axis remains
centered. The PPM decoder accepts seven-channel frames and reports CH1–CH7 in
the table's order. Endpoint calibration is applied to CH1–CH4, and CH5–CH7 are
scaled linearly. In PPM mode, CH1 maps to X and CH2 to Y. In PCM mode, the stick
axes are swapped: CH2→X and CH1→Y. PCM also uses CH4→Z, CH3→Rx (reversed),
CH6→Ry, CH5→Rz, CH8→Slider 1, and CH7→Slider 2. GPIO21, GPIO20, and GPIO6 map
to Buttons 1–3; GPIO5/Button 4 is only the protocol selector. Axis names in the
MSFS device-mapping screen may vary by Windows driver; move each control
physically and assign it to the appropriate simulator control.

When PCM mode is selected or a signal times out, channels reset to calibration
centers (CH1=454, CH2=513, CH3–CH8=510), and HID axes remain centered.

PPM uses a 1000 µs minimum, 1500 µs center, and 2000 µs maximum. The code clips
values outside 1000–2000 µs. If no valid PPM frame arrives for 300 ms, all seven
PPM axes return to center. Connect only the selected protocol signal to GPIO4
at a safe 3.3 V logic level. Do not connect negative voltages, voltages above
3.3 V, or unknown levels directly to the ESP32-C3. Use an appropriate
buffer/level converter and verify it by measurement. Note that the PPM trainer
output is not raw PCM1024. PCM mode requires an appropriate PCM digital output
and common GND.

PPM pulses are first scaled to 1000 µs = -32767, 1500 µs = 0, and 2000 µs =
32767. CH1–CH4 use the measured endpoints in `PPM_AXIS_CALIBRATION`: X
-25427..28310, Y -25880..28310, Z -25754..26660, and Rx -25628..28310.
Measurements place the PPM X center at approximately 1518 µs and Y center at
approximately 1449 µs. PCM X center is set to approximately 513 for CH2, and
PCM Y center to 454 for CH1. Actual centers must be verified again on the
device. The negative and positive sides of the center are scaled separately,
the result is clipped to -32767..32767, and Rx direction is reversed. CH5–CH7
are scaled directly; no additional calibration is applied to yaw or the slider.

With `-DPPM_DEBUG=1` in `platformio.ini`, serial diagnostics are enabled.
Rebuild and upload after changing the setting. At 115200 baud, PPM mode reports
`PPM:` counters and `CH=` pulse widths, while PCM mode reports `PCM:` edge,
sync, and frame counters. For PPM, `edges=0` means no edge was detected on
GPIO4. For PCM, if `edges` increases while `sync=0`, the expected sync pulse was
not observed. If the selector or transmitter menu is set to the wrong mode,
frames cannot be decoded. With `PPM_DEBUG=0`, serial diagnostics are disabled.
`monitor_speed = 115200` only sets the serial connection speed.

| Function | ESP32-C3 GPIO | Connection |
|---|---:|---|
| Trainer output | GPIO4 | Selected PPM or PCM signal; verify input electrical level |
| Buzzer | GPIO2 | 3.3 V-compatible active buzzer module |
| Battery voltage | GPIO0 | Midpoint of a voltage divider suitable for 3S |
| Battery-measurement control | GPIO7 | 2N7000 gate through 1k resistor |
| HID buttons 1–3 | GPIO21, GPIO20, GPIO6 | Button between GPIO and GND |
| Mode selector (Button 4) | GPIO5 | ON/LOW = PCM; OFF/HIGH = PPM |

All inputs use `INPUT_PULLUP`; they are ON/pressed when connected to GND.
Button 4 state is read with 25 ms debounce. Button 4 is not reported as another
HID button or event. GPIO20 and GPIO21 are also labeled `RX` and `TX` on the
board. Because this project uses USB CDC serial, they can be used as digital
inputs. Use other GPIO pins if UART is needed.

With `PPM_DEBUG=1`, HID press/release events for Buttons 1–3 after debounce and
Button 4 mode changes are written to the serial monitor at 115200 baud. Once per
second, the selector's raw/stable state and GPIO7/GPIO9 values are printed.
`raw=LOW` means ON and `raw=HIGH` means OFF. GPIO7 controls battery measurement;
when it is HIGH for approximately 50 ms, the transition is also written to the
serial port. GPIO9 is read as an input without internal pull-up or pull-down;
its level may be unstable when disconnected.

GPIO2 is a strapping pin: verify that the buzzer circuit does not force this pin
LOW during power-up or reset and that the board starts normally. The buzzer
chirps twice when BLE connects and three times on disconnect; with no active BLE
connection, it chirps briefly once every 60 seconds. This status warning uses
the active connection count in the NimBLE server rather than the HID library's
connection flag. Connect directly to GPIO2 only an active buzzer compatible with
3.3 V and within the GPIO's safe current limits; use an appropriate driver
transistor for a buzzer with a higher current requirement.

At startup and when GPIO5 changes mode, the buzzer announces the selected mode
in Morse code at approximately 23 WPM: PPM (`.--. .--. --`) or PCM
(`.--. -.-. --`). During rapid mode
changes, only the final selected mode is announced.

## Battery measurement

For a 3S Li-ion battery, the present-divider ratio is approximately 6.182:1.
Do not apply battery voltage directly to GPIO0. The previous single-cell
100k/100k divider is unsuitable for 3S: at 12.6 V it applies 6.3 V to GPIO0.

The GPIO7-switched divider should be wired as follows. Select resistors and
MOSFETs according to the 3S battery voltage, tolerances, and maximum expected
voltage; verify MOSFET voltage limits and pin order from the datasheets.

```text
Battery + ── P-channel MOSFET source
             P-channel MOSFET drain ── Rtop ──┬── GPIO0
                                              └── Rbottom ── GND
P-channel MOSFET gate ── 100k ── Battery +
          │
          └── 2N7000 drain
              2N7000 source ── GND
              2N7000 gate ── 1k ── GPIO7
                     │
                    100k
                     │
                    GND
Battery - ── ESP32 GND
```

The Rtop/Rbottom ratio should be approximately 5.182:1. Verify the actual
resistors and GPIO0 voltage with a multimeter. If ESP32 power is off while
GPIO0 remains connected, the voltage can cause reverse powering; design the
measurement circuit accordingly.

Move the previous GPIO3 battery-control wire to GPIO7. On startup and every
60 seconds afterward, GPIO7 is driven HIGH, the circuit waits 50 ms, 16 samples
are read from GPIO0, and GPIO7 is driven LOW. **10.5 V = 0%**, **12.6 V =
100%**; intermediate values are calculated linearly and clamped from 0 to 100.
This is only an approximate indicator: it is not battery protection or a safe
discharge cutoff and does not indicate cell balance.

For the simultaneous measurements provided, battery voltage is 11.740 V and
GPIO0 voltage is 1.899 V; voltage is calculated as `ADC reading * 11740/1899`.
An ADC reading may differ from the multimeter reading. After uploading the
firmware, compare the `ADC` value in the serial monitor with a simultaneous
multimeter battery measurement. If necessary, update
`BATTERY_CALIBRATION_ADC_MV` in `src/main.cpp` to the serial-monitor ADC value,
and `BATTERY_CALIBRATION_REFERENCE_MV` to the corresponding multimeter reading.

Evaluate GPIO0 voltage in the switched circuit only while measuring (GPIO7
HIGH). The serial monitor line `Battery: ... mV, ...% (ADC: ... mV)` shows the
calculated battery voltage, percentage, and ADC reading. At 11.740 V, the
indicator is approximately 59%.

The percentage is exposed through the standard BLE Battery Service. Battery
voltage can be read or notified from characteristic
`7f4a9002-2b9b-4c72-91d2-8f25d492c0a0` in the project-specific GATT service:
**2 bytes, little-endian, millivolts**. `0xFFFF` means that no valid measurement
is available. Measurement errors are written to the serial port and the last
valid value is retained. Windows does not guarantee that it will display the
voltage; a BLE client must read this characteristic.

## BLE/GATT joystick operation

### Windows joystick name

The Bluetooth name and custom GATT UUIDs do not determine the `joy.cpl` name.
Windows may use a common `OEMName` registry entry for devices using the library
default `VID_E502&PID_BBAB`. Changing that entry can affect all devices with the
same VID/PID. The current identity is retained and no alternate `joy.cpl` names
are provided unless the following configuration is completed.

Requested product IDs were prepared as `0x7A01` for E-Sky 6ax6b, `0x7A02` for
E-Sky 7ax5b, `0x7A03` for Flight Controller, and `0x7A04` for RC Controller,
but they are **not yet enabled**. Add
`-DJOYSTICK_BLE_COMPANY_ID=0x....` under `build_flags` in each project's
`platformio.ini`, using a Bluetooth SIG Company Identifier for which you have
permission. If needed, you may also specify a PID you are authorized to use
under that identity with `-DJOYSTICK_PRODUCT_ID=0x....`; a PID is not accepted
by itself. Allocation or non-conflict of the requested PIDs has not been
verified. Random or unowned values may cause device or driver conflicts. In
Generic mode, the BLE library identifies VID source as Bluetooth SIG, not USB.

Upload each firmware to its board and remove the old Bluetooth record before
pairing again. Check the hardware ID in Windows Device Manager. Back up the
registry and set the `OEMName` value only under
`HKEY_CURRENT_USER\System\CurrentControlSet\Control\MediaProperties\PrivateProperties\Joystick\OEM\VID_XXXX&PID_YYYY`
for the matching hardware ID. If the key does not exist or does not match, do
not modify other device entries. You may need to reopen `joy.cpl` or restart the
session. This procedure has not been validated on Windows or real hardware;
simulator assignments and Windows calibration may need to be redone. The BLE
standard HID UUIDs are not changed.

This board uses the ESP32-BLE-Gamepad **Generic HID** joystick report. The battery-voltage GATT service shares the NimBLE server with HID, and its service UUID is included in the scan response. If the Windows BLE service cache is stale, remove the device and pair again.

## Firmware upload

1. In VS Code, install the PlatformIO extension and open the `RC_Controller_AIO` folder.
2. Connect the ESP32-C3 SuperMini by USB; build and upload the `esp32c3` environment.
3. Remove any old pairing and pair **RC Controller** in Windows Bluetooth settings.
   All three firmware variants advertise the same name, so pairing multiple boards
   can be confusing; pair them one at a time and check their device addresses.
4. With PPM selected on the transmitter, set the GPIO5 selector to OFF; with PCM
   selected, set it to ON. Verify the trainer signal on GPIO4 and the diagnostic
   counters for the selected mode; map the axes and the three HID buttons on
   GPIO21, GPIO20, and GPIO6 in the MSFS Controls screen.

## API reference and validation status

- ESP32-BLE-Gamepad v0.8.0 Generic mode defines 8 fields with
  `setAxes(x,y,z,rx,ry,rz,s1,s2)` and allows selection with `setWhichAxes()`.
  This firmware uses the first seven axes in PPM and reports all eight axes in
  PCM. The PlatformIO dependency is pinned to the v0.8.0 git tag.
- The battery-voltage service shares the NimBLE server with HID. Connection and battery measurement require validation on real hardware.

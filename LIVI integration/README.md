# LIVI integration for Open-TV-COMAND

Display media metadata on a supported Mercedes-Benz instrument cluster (IC) and forward selected vehicle signals from the COMAND CAN bus to [LIVI](https://github.com/f-io/LIVI), using an [Open-TV-COMAND](../README.md) STM32/CANable USB bridge.

> **Status:** Experimental LIVI 11 integration. The repository code targets LIVI Core IPC protocol **12**. The protocol, VSS publishing command and cluster character mappings must be checked against the exact LIVI and STM32 firmware builds installed in your vehicle. The documentation below describes the current source, not a fully validated end-to-end installation.

## Instrument-cluster photo

The main repository already includes a photo demonstrating the COMAND-to-IC text output:

<p align="center">
  <img src="../pic/ASCII-IC.jpg" alt="Mercedes instrument cluster displaying text sent over Open-TV-COMAND USB CDC and CAN" width="75%">
</p>

**Photo needed:** Replace or supplement this generic text-output photo with a real, clearly readable photograph of the *LIVI integration running on the instrument cluster*, ideally showing a track title or connected phone name. Suggested path: `../pic/LIVI-IC.jpg`. After the photo is committed, uncomment the following HTML block and update its caption. Do not use a mock-up as proof of hardware operation.

<!--
<p align="center">
  <img src="../pic/LIVI-IC.jpg" alt="LIVI track metadata displayed on the Mercedes instrument cluster through Open-TV-COMAND" width="75%">
  <br><em>Live LIVI track metadata on the Mercedes instrument cluster.</em>
</p>
-->

## How it works

```text
  iPhone / Android phone
           |
   CarPlay / Android Auto
           |
        LIVI Core
       (Unix IPC)
           |
     LiviToSerial.py
           |
       USB CDC-ACM                 Mercedes COMAND CAN bus
           |                                  |
   STM32 / CANable  <------------------------+
           |
       CAN 0x264
           |
   Instrument cluster (IC)
```

The bridge also receives CAN frames from the STM32 and attempts to publish decoded speed, transmission, ambient-light and dimmer signals to LIVI through its command-line VSS API. Video delivery to the **COMAND display** is a separate RGBS/TV-input path; this Python script does not generate video.

## Files

| File | Purpose |
| --- | --- |
| [`LiviToSerial.py`](LiviToSerial.py) | LIVI IPC, media display, serial/CAN reception and vehicle-signal publishing. |
| [`LiviToSerial.service`](LiviToSerial.service) | Example systemd service for a Raspberry Pi user named `pi`. |
| [`IC_Charset_Test.py`](IC_Charset_Test.py) | Sends raw test bytes with their hexadecimal labels to the IC. |
| [`flash_stm32.sh`](flash_stm32.sh) | Optional STM32 DFU flashing helper; flashes firmware and restarts the service. |

## Compatibility and requirements

- A Mercedes COMAND 2.0/2.5 installation with a cluster that accepts the TV text messages. Not all vehicles and clusters support this feature.
- An STM32/CANable running the corresponding [Open-TV-COMAND firmware](../Open%20TV%20COMAND/), connected to the appropriate vehicle CAN bus. Consult the [main project README](../README.md) for the wiring and firmware setup.
- Raspberry Pi or another Linux host with Python 3, `systemd` (for the example service) and access to the board's CDC-ACM port (usually `/dev/ttyACM0`).
- A LIVI build exposing **Core IPC protocol 12**, compatible with the code currently in `LiviToSerial.py` (LIVI 11 development builds). **LIVI 10.x is not supported by this script.**
- Optional but recommended: `python3-unidecode` for more readable transliteration of Unicode characters that have no confirmed IC mapping.

The bridge uses the Python standard library for serial I/O (`termios`); `pyserial` is **not** required.

## Installation (example for Raspberry Pi user `pi`)

These instructions assume that the service's existing paths, `/home/pi/LiviToSerial.py` and `/home/pi`, match your system. Adjust the unit if your account or installation directory is different.

```bash
sudo apt update
sudo apt install python3-unidecode

# From a local clone of this repository:
cp 'LIVI integration/LiviToSerial.py' /home/pi/LiviToSerial.py
sudo install -m 644 'LIVI integration/LiviToSerial.service' \
  /etc/systemd/system/LiviToSerial.service

python3 -m py_compile /home/pi/LiviToSerial.py
sudo systemctl daemon-reload
sudo systemctl enable --now LiviToSerial.service
sudo systemctl status LiviToSerial.service
```

**Permissions:** The service runs as `User=pi`. That user must be allowed to open `/dev/ttyACM0` (commonly via the `dialout` group). Check the actual device ownership before changing permissions:

```bash
ls -l /dev/ttyACM0
id pi
# If /dev/ttyACM0 is owned by group dialout and pi is not a member:
sudo usermod -aG dialout pi
# Re-log in / restart the service after the new group membership takes effect.
```

**LIVI access:** The script looks for the Core Unix socket under the current user's runtime directory, `/run/user/<uid>/livi/core.sock`, or `/tmp/livi-<uid>/core.sock`. If LIVI runs as a *different Linux user*, socket access and environment settings may need adjusting. Merely changing the socket path does not grant access to another user's protected runtime directory.

Check the resulting service output:

```bash
journalctl -u LiviToSerial.service -f
```

For clearer logs, consider changing `StandardOutput=inherit` and `StandardError=inherit` in the supplied unit to `journal` after verifying your systemd setup.

## Configuration

Environment variables recognized by `LiviToSerial.py`:

| Variable | Default | Description |
| --- | --- | --- |
| `COMAND_SERIAL` | `/dev/ttyACM0` | STM32 USB CDC device. |
| `LIVI_CORE_SOCKET` | Auto-detected | Override Unix Core IPC socket. |
| `LIVI_APPIMAGE` | Auto-detected | Explicit LIVI executable used for `api publish`. |
| `XDG_RUNTIME_DIR` | Inherited | Helps locate the per-user LIVI socket. |

Constants inside the script control display timing: **8 encoded bytes** per frame, **2 seconds** before a long title starts scrolling, and **0.5 seconds** between scrolling steps.

The VSS publisher invokes `livi-core api publish` or the corresponding LIVI AppImage CLI. Availability and argument compatibility of this command must be confirmed on the exact LIVI build. Vehicle speed currently uses the path `Speed` in the code; validate that path and the physical decoding before treating it as reliable telemetry.

## Instrument-cluster display priority

Only **one text source** is displayed at a time; the items below are fallbacks, not a cycle of messages.

1. No LIVI IPC connection: `OFFLINE` (during initial startup: `STARTING`).
2. Playback active: **track title**, otherwise **application name**, otherwise **playback source**.
3. No active playback but a projection session is active: **connected device name**, otherwise the protocol (`CARPLAY`, `AND AUTO` or `AIRPLAY`).
4. No relevant session: `LIVI`.

When a different text value arrives, the script immediately sends its first eight encoded bytes and restarts scrolling if the string is longer than eight bytes. The two-second delay applies **only to scrolling**, not to the initial text update. End-to-end reaction time on a physical IC has not been measured.

The phone's name is selected from the active devices whose projection protocol matches the current session. If the state is ambiguous, the protocol label is shown rather than guessing which phone is in use.

## Extended characters / Mercedes IC charset

The display path sends single bytes, not UTF-8. `LiviToSerial.py` uses Unicode normalization, then the editable `MERCEDES_CHARSET` dictionary. Standard printable ASCII passes through unchanged. Characters not in the dictionary are transliterated where possible.

```python
MERCEDES_CHARSET = {
    # Example mapping — enable only after confirming the glyph on your IC:
    # 'Ä': 0xD1,
}
```

**Important:** The current committed script already has several extended entries **enabled**, including some that were only hypotheses in the previous HU/NAV character research (for example `0xC5`, `0xD4`, `0xD5` and `0xD8`). These are **not yet proven to render correctly in the IC TV-text path**. Review or comment out unverified entries before relying on them. A glyph seen on the COMAND head unit or NAV screen does not prove that the instrument cluster uses the same mapping.

### Scan the IC character table

The test utility sends eight-byte records in the following layout:

```text
ASCII hex | spaces/brackets | one raw test byte
   8 0   [       <0x80>        ]
```

For example, the transmitted byte sequence for code `0x80` is `38 30 20 5B 20 80 20 5D`. The hexadecimal label remains plain ASCII so that it can be read on a video recording even when the tested byte renders as an unexpected glyph.

**Stop the normal service first: two processes must not write to the same USB CDC port simultaneously.**

```bash
sudo systemctl stop LiviToSerial.service
python3 'LIVI integration/IC_Charset_Test.py' --start 80 --end FF --interval 0.5
sudo systemctl start LiviToSerial.service
```

To scan the entire byte range:

```bash
python3 'LIVI integration/IC_Charset_Test.py' --start 00 --end FF --interval 0.5
```

The full `00..FF` scan is **256 frames / approximately 128 seconds**; `80..FF` is **128 frames / approximately 64 seconds**. Codes `0x00..0x1F` and `0x7F` may have control or terminator semantics, and a code may be consumed by the STM32/CAN protocol instead of appearing as a printable glyph. In particular, **`0x00` is a terminator in the current STM32 IC-message construction**; do not conclude that an invisible glyph means the font lacks the character.

Record the IC screen in one uninterrupted video, ideally with sufficient exposure and focus to read both the ASCII hex label and the glyph. When reviewing the footage, record `HEX → observed glyph → Unicode → evidence (video timestamp/photo) → confidence`. Enable confirmed mappings in `MERCEDES_CHARSET` and re-test the same bytes via the normal integration path.

## CAN signals received from COMAND

| CAN ID | Current decoder behavior | Caveat |
| --- | --- | --- |
| `0x0448` | Interprets `E4 00 02` as reverse; `E4 00 01` as non-reverse and publishes a selected-gear VSS value. | `01` is *not proof of physical Drive gear*; verify across gear positions. |
| `0x0464` | Parses selected byte fields for day/night, dimmer and a tentative speed value. | Signal layout and speed scaling require hardware validation. |

The script prints received `RX ID ... HEX ...` and `TX ID ...` lines from the STM32 if supplied by the firmware. It does **not** write a `cardata.json` file. The firmware in the current repository appears to format CAN **RX** messages; do not assume that `TX ID` logging exists without checking the flashed firmware.

The reverse-camera behavior additionally depends on LIVI settings and a working configured camera. A received reverse signal does not by itself guarantee that the video switches.

## Firmware flashing (optional)

`flash_stm32.sh` can request the STM32 DFU bootloader using the CDC command `DFU_BOOT`, flash a firmware `.bin`, and restart the service. This writes the microcontroller's flash memory; **it is not needed to install or update `LiviToSerial.py`**.

The script currently expects:

- Firmware at `/home/pi/Open TV COMAND.bin`.
- CDC port `/dev/ttyACM0`.
- Systemd unit `LiviToSerial.service`.

Read and adjust the script before using it. See the [main README](../README.md) for DFU instructions and the project releases for firmware artifacts.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| `OFFLINE` stays on the cluster | LIVI Core version/protocol, socket location and Linux user permissions; inspect `journalctl`. |
| No text on the cluster | `/dev/ttyACM0`, service access to the serial device, STM32 firmware, CAN wiring, IC TV-text support. |
| Unknown/wrong accented characters | Check `MERCEDES_CHARSET`; test the raw byte with `IC_Charset_Test.py`. |
| No reverse-camera switching | Confirm frame decoding, LIVI VSS publishing, and LIVI camera auto-switch configuration. |
| No speed or dimmer updates | Inspect actual incoming CAN logs and compare with the current decoder; do not assume an unverified signal mapping is correct. |
| Test tool fails to open USB serial | Stop the background service and check the device path/permissions. |

## Related documentation

- [Open-TV-COMAND main README](../README.md) — firmware, wiring, USB HID and USB CDC overview.
- [CAN protocol research](../CAN%20COMAND%202.0-2.5%20protocol/) — vehicle-side protocol notes.
- [CAN logs](../LOG%20CAN/) — observations for validating decoder assumptions.
- [LIVI upstream](https://github.com/f-io/LIVI) — external project, independently maintained.

## License and support

This directory is part of [Open-TV-COMAND](../README.md), distributed under [GPL-3.0-or-later](../LICENSE). For installation issues, firmware compatibility questions or documented IC glyph observations, use the [project issue tracker](https://github.com/niz93/Open-TV-COMAND/issues).


# Open TV for COMAND 2.0 / 2.5 / 2.0 MOPF

An open-source TV tuner emulator for Mercedes-Benz Bosch COMAND 2.0 / 2.5 / 2.0 MOPF, designed to integrate modern infotainment systems while retaining the original head unit, display and controls.

The project enables Apple CarPlay and Android Auto integration, USB HID control, instrument cluster text output and vehicle telemetry.

Potential compatibility with VAG RNS-D and RNS-MFD is also being considered.

[Instructions for the youngest and most inexperienced. Integration of Carplay, Android Auto in COMAND 2.0 2.5.](https://github.com/niz93/Open-TV-COMAND/wiki/Instructions-for-the-youngest-and-most-inexperienced.-Integration-of-Carplay,-Android-Auto-in-COMAND-2.0-2.5.)
[Инструкция для самых маленьких и неопытных. Интеграция Carplay, Android Auto в COMAND 2.0/2.5.](https://www.drive2.ru/l/741129387188950679/)

<p align="center">
  <img src="pic/CP_on_COMAND.jpg" alt="Apple CarPlay on Mercedes-Benz COMAND" width="75%" />
</p>

## Table of contents

- [Overview](#overview)
- [Firmware installation](#firmware-installation)
- [COMAND to USB HID key mapping](#comand-to-usb-hid-key-mapping)
- [Software-triggered STM32 DFU mode](#software-triggered-stm32-dfu-mode)
- [Automated firmware updates from Linux](#automated-firmware-updates-from-linux)
- [Instrument cluster text output](#instrument-cluster-text-output)
- [LIVI integration](#livi-integration)
- [COMAND display and EDID](#comand-display-and-edid)
- [CAN bus protocol research](#can-bus-protocol-research)
- [Potentially compatible head units](#potentially-compatible-head-units)
- [Support and contributions](#support-and-contributions)
- [License](#license)

## Overview

Open-TV-COMAND runs on the [MKS CANable V1.0](https://github.com/makerbase-mks/CANable-MKS) (STM32F072) and emulates the original TV tuner over the vehicle CAN bus.

### Features

- Original COMAND TV mode activation.
- USB HID keyboard emulation.
- COMAND front panel and steering wheel button support.
- Instrument cluster text output via USB CDC-ACM.
- CAN bus data forwarding to a Linux host.
- [LIVI integration](LIVI%20integration) with media metadata and vehicle telemetry.
- Software-triggered STM32 DFU bootloader.
- [Custom EDID profiles](EDID) for the original COMAND display.

## Firmware installation

### Initial installation via USB DFU

1. Install the BOOT jumper on the MKS CANable V1.0.
2. Open [DfuSeDemo](https://www.st.com/en/development-tools/stsw-stm32080.html).
3. Download [Open.TV.COMAND.over.CANable.dfu](https://github.com/niz93/Open-TV-COMAND/releases/latest/download/Open.TV.COMAND.over.CANable.dfu) from the latest release.
4. Connect the CANable board to your computer via USB.
5. Flash the downloaded firmware.
6. Disconnect the CANable board from USB.
7. Remove the BOOT jumper.
8. Connect the CAN interface to COMAND (connector C2, pins 17 and 18).
9. Connect the CANable board to your host device via USB.

The device is now ready to emulate the original TV tuner and forward COMAND button presses as USB HID keyboard events.

Subsequent firmware updates can be performed using the software-triggered DFU mode without reinstalling the BOOT jumper.


## COMAND to USB HID key mapping

| COMAND CAN key | HID key D-pad mode (default)*| HID key numeric mode* | Long press function** |
|----------------|:---------------------------:|:--------------------:|:-------------------:|
| 0 | KEY_KP0    |  KEY_KP0  |
| 1 | KEY_KP1    |  KEY_KP1  |
| 2 | KEY_UP     |  KEY_KP2  |
| 3 | KEY_KP3    |  KEY_KP3  |
| 4 | KEY_LEFT   |  KEY_KP4  |
| 5 | KEY_ENTER  |  KEY_KP5  | toogle key mode |
| 6 | KEY_RIGHT  |  KEY_KP6  |
| 7 | KEY_KP7    |  KEY_KP7  |
| 8 | KEY_DOWN   |  KEY_KP8  |
| 9 | KEY_KP9    |  KEY_KP9  |
| * | KEY_KPASTERISK |  KEY_KPASTERISK  | open sound setting for TV |
| # | KEY_KPDOT      |  KEY_KPDOT       |
| Back     | KEY_B |  KEY_B  |
| Forward  | KEY_N |  KEY_N  |
| Back Steering Wheel Key     | KEY_B |  KEY_B  |
| Forward Steering Wheel Key  | KEY_N |  KEY_N  |
| Press encoder | KEY_ENTER |  KEY_ENTER  |
| RET  | KEY_BACKSPACE |  KEY_BACKSPACE  |
| Encoder + rotary  | KEY_KPPLUS |  KEY_KPPLUS  |
| Encoder - rotary  | KEY_KPMINUS |  KEY_KPMINUS  |
| Open TV mode***     | KEY_F1 |  KEY_F1  |
| Close TV mode***    | KEY_F2 |  KEY_F2  |
| On background sound | KEY_F1 |  KEY_F1  |
| Mute                | KEY_F2 |  KEY_F2  |
| UNMute (same key)   | KEY_F1 |  KEY_F1  |
| Power off  | KEY_F5 |  KEY_F5  |

*hex HID code see in Open TV COMAND/Core/Inc/usb_hid_keys.h

**Press and hold the button for more than 5 seconds

***Pressing the TV button and any other


## Software-triggered STM32 DFU mode 

The firmware supports switching the STM32 into its built-in DFU bootloader directly through the USB CDC-ACM interface, without manually changing the BOOT jumper.

### How to use switch to DFU STM32, Entering DFU mode

Open the CDC-ACM in your OS and send the `"DFU_BOOT"` string 

When the STM32 enters DFU mode, the board returns `"DFU_BOOT_OK"` and the host detects the USB device (0483:df11), which enumerates as a USB DFU Device.

## Automated firmware updates from Linux

The project includes an automated deployment script `flash_stm32.sh` to update the STM32 microcontroller firmware directly from a Linux host (e.g., Raspberry Pi or Orange Pi) without manual hardware jumper switching.

### Features DFU STM32 update
* **Automated Service Management:** Safely stops the `LiviToSerial.service` background sync tool before flashing and automatically restarts it after completion.
* **CDC-ACM Soft Trigger:** Sends a `DFU_BOOT` command over the virtual serial port (`/dev/ttyACM0`) to smoothly switch the microchip from normal emulator mode into the STMicroelectronics internal DFU bootloader.
* **Smart Mode Detection:** Checks if the device is already in DFU mode to skip the trigger phase, preventing errors if a previous flash cycle failed.
* **Verification & Safety Check:** Validates firmware file presence, checks for proper USB enumeration via a polling loop, and verifies successful service deployment using systemd.

### Prerequisites DFU STM32 flash
Ensure `dfu-util` is installed on your host system:

```
sudo apt-get install dfu-util
```

Download and make executable `flash_stm32.sh`

```
sudo wget -O "/home/pi/Open TV COMAND.bin" https://github.com/niz93/Open-TV-COMAND/releases/latest/download/Open.TV.COMAND.over.CANable.bin
sudo chmod +x  ./flash_stm32.sh
```

### How to Run DFU STM32 flash

Download Open TV COMAND.bin in your "home/pi" directory from releases

```
sudo wget -O Open\ TV\ COMAND.bin https://github.com/niz93/Open-TV-COMAND/releases/latest/download/Open.TV.COMAND.over.CANable.bin
```

and run flash script:

```
./flash_stm32.sh
```
### Script configuration
Before executing, ensure the following parameters inside `flash_stm32.sh` match your system paths:
* `PORT`: Path to the virtual COM port (Default: `/dev/ttyACM0`)
* `FIRMWARE_BIN`: Absolute path to your compiled pure binary file (Default: `/home/pi/Open TV COMAND.bin`)
* `SERVICE_NAME`: The systemd service to manage (Default: `LiviToSerial.service`)

## Instrument cluster text output

On compatible Mercedes-Benz instrument clusters (IC), Open-TV-COMAND can display up to eight characters using the original TV tuner CAN protocol.

Text is sent directly to the USB CDC-ACM interface without additional framing or line endings.

- Maximum text length: 8 bytes.
- Standard ASCII support.
- Extended Mercedes character encoding under investigation.
- Single-byte character encoding.
- Send raw character bytes rather than UTF-8 sequences.
- CAN message ID: `0x0264`.
- TV text identifier: `0x47`.

The USB CDC-ACM interface can be accessed from Windows, Linux or any other operating system supporting virtual serial ports.

<p align="center">
  <img src="pic/ASCII-IC.jpg" alt="Instrument cluster text output" width="75%" />
</p>

## LIVI integration

Open-TV-COMAND provides bidirectional integration with [LIVI](https://github.com/f-io/LIVI), an open-source infotainment system supporting Apple CarPlay and Android Auto.

### Features

| Feature | Description |
|---|---|
| Media metadata | Track title on the original instrument cluster |
| Connected device | Phone name when media is not playing |
| Text scrolling | Automatic scrolling of long titles |
| Character encoding | Custom Mercedes IC character mapping |
| Reverse gear | Automatic reverse camera trigger through LIVI |
| Vehicle speed | CAN-based vehicle speed reporting |
| Day/night mode | Automatic synchronization with COMAND |
| Display dimmer | Dashboard brightness synchronization |
| LIVI Core IPC | Event-driven media and device state updates |
| VSS API | Vehicle telemetry integration |

The current implementation targets LIVI 11 and does not require modifications to LIVI itself.

**[LIVI integration — Installation and documentation](LIVI%20integration)**

## COMAND display and EDID

Custom EDID profiles designed for the original COMAND display using its analog RGBS TV input.

The profiles are intended to improve pixel alignment and video timing compatibility with modern HDMI video sources.

- Sharp LQ5AW136 LCD panel.
- Custom progressive and interlaced video timings.
- Pixel alignment and visible area adjustment.
- HDMI-to-VGA and RGBS integration.
- Display color response measurements.
- ICC color profiles and digital color correction.

**[EDID profiles and technical documentation](EDID)**

## CAN bus protocol research

The project also documents the original Mercedes-Benz COMAND CAN bus communication, including TV tuner emulation, instrument cluster communication and vehicle telemetry.

The collected CAN logs and protocol documentation are available for further research and development.

- [COMAND 2.0 / 2.5 CAN protocol](CAN%20COMAND%202.0-2.5%20protocol)
- [Recorded CAN bus logs](LOG%20CAN)
- [STM32 firmware source code](Open%20TV%20COMAND)

## Potentially compatible head units

Open-TV-COMAND targets early Bosch / Blaupunkt infotainment
systems equipped with an external TV tuner interface.

The following list identifies potentially compatible hardware
and related head units for further research.

Compatibility with individual part numbers has not necessarily
been verified.

### Compatibility status

| Status | Description |
|---|---|
| Verified | Tested with Open-TV-COMAND |
| Potential | Potentially compatible hardware |
| Unknown | Further hardware or protocol investigation required |
| Not supported | Confirmed incompatible |

### Mercedes-Benz — COMAND 2.0

| Vehicle platform | Region | OEM part numbers | Status |
|---|---|---|---|
| W163 | ECE | `A1638201489`, `A1638203689` | Potential |
| W208 | ECE | `A2088203089`, `A2088203489`, `A2088203789`, `A2088204089`, `A2088204489` | Potential |
| W208 | USA | `A2088203189`, `A2088203589`, `A2088203889` | Unknown |
| W210 | ECE / UK | `A2108204889`, `A2108205189`, `A2108205489`, `A2108205689` | Potential |
| W210 | USA | `A2108204989`, `A2108205289` | Unknown |
| W210 | USA | `A2108205589` | Unknown — no factory TV support reported |
| W203 / W209 | ECE | `A2038209189`, `A2038209689`, `A2038273642`, `A2038275242` | Potential |
| W203 / W209 | USA | `A2038209289`, `A2038273142`, `A2038273742`, `A2038275342` | Unknown |
| W203 / W209 | Japan | `A2038209389`, `A2038272342`, `A2038275442` | Unknown |
| W463 | ECE | `A4638201089`, `A4638201589`, `A4638201689` | Potential |
| W463 | USA | `A4638201889` | Unknown |
| W463 | Japan | `A4638201789` | Unknown |
| R230 | ECE | `A2308200589`, `A2308202589` | Potential |
| R230 | USA | `A2308200689` | Unknown |
| R230 | Japan | `A2308202389`, `A2308202989` | Unknown |

### Mercedes-Benz — COMAND 2.5

| Vehicle platform | Version | OEM part numbers | Status |
|---|---|---|---|
| W220 / C215 | Early non-DX | `A2208200389`, `A2208204689` | Unknown |
| W220 / C215 | DX | `A2208207126`, `A2208203489`, `A2208203789`, `A2208204089`, `A2208204889`, `A2208270442` | Potential |
| W220 / C215 | USA | `A2208200489`, `A2208203589`, `A2208204189` | Unknown |

### Mercedes-Benz — COMAND 2.0 MOPF (16:9)

| Vehicle platform | Version | OEM part numbers | Status |
|---|---|---|---|
| W220 / C215 | ECE | `A2208205889` | Potential |
| W220 / C215 | USA | `A2208205989` | Unknown — no TV button |
| W220 / C215 | Without navigation | `A2208271442` | Unknown |

### Audi — Navigation Plus RNS-D

| Vehicle platform | OEM part numbers | Status |
|---|---|---|
| A3 8L | `8L0035192D`, `8L0035192F`, `8L0035192G` | Potential |
| A4 B5 | `8D0035192D` | Unknown |
| A4 B5 | `8D0035192E`, `8D0035192G` | Potential |
| A4 B6 | `8E0035192`, `8E0035192A`, `8E0035192B` | Potential — verify RNS-D hardware |
| A6 C5 | `4B0035192A`, `4B0035192E` | Unknown |
| A6 C5 | `4B0035192F`, `4B0035192H`, `4B0035192K`, `4B0035192L`, `4B0035192M` | Potential |
| A8 D2 | `4D0035192C`, `4D0035192E` | Unknown |
| A8 D2 | `4D0035192H`, `4D0035192M` | Potential |

### Volkswagen — RNS-MFD (MFD1)

| Vehicle platform | OEM part numbers | Status |
|---|---|---|
| Golf / Bora / Passat | `3B0035191D`, `3B0035191DX`, `3B0035191G` | Potential |
| Golf / Bora / Passat | `3B0035191F` | Unknown |
| Golf / Passat | `1J0035191` | Unknown — verify display type |
| Sharan | `7M0035191` | Unknown — verify display type |
| Lupo / Polo | `6N0035191` | Unknown — verify display type |
| Transporter | `7H0035191` | Unknown — verify hardware |

### Other related head units

| Manufacturer | Head unit | OEM part numbers | Status |
|---|---|---|---|
| Škoda | MFD | `1U0035191A`, `1U0035191AX` | Unknown |
| Škoda | MFD | `1U0035191B` | Potential |
| SEAT | Navigation system | `7M7035191C`, `7M7035191CX` | Unknown |
| Ford | TravelPilot MFD | Not yet identified | Unknown |

> [!IMPORTANT]
> COMAND 2.0, COMAND 2.5 and COMAND 2.0 MOPF are
> early-generation Bosch / Blaupunkt systems.
>
> COMAND APS NTG1, NTG2, NTG2.5 and other NTG systems
> are different hardware generations and are outside
> the current project scope.
>
> VAG MFD2, MCD, RNS-E, RNS 510 and later navigation
> systems are also outside the current project scope.

> [!NOTE]
> Hardware similarity does not guarantee protocol compatibility.
> Regional firmware, TV input availability, CAN bus configuration,
> display timings and instrument cluster communication may differ.
>
> VAG part numbers ending in X may identify factory exchange units
> rather than separate hardware revisions.
>
> Some head units may require firmware changes or additional
> hardware adaptations.

### Compatibility reports

If you have tested Open-TV-COMAND with a head unit listed above,
or with another related navigation system, please open an
[issue](https://github.com/niz93/Open-TV-COMAND/issues).

Please include:

- Vehicle model and production year.
- Head unit OEM part number.
- Bosch / Blaupunkt manufacturer part number.
- Hardware and software versions.
- Regional version.
- TV mode activation result.
- USB HID control result.
- Instrument cluster text output result.
- CAN bus logs, if available.
- Photographs of the head unit and its identification label.

## Support and contributions

Bug reports, compatibility reports, feature requests and contributions are welcome.

- [Report an issue](https://github.com/niz93/Open-TV-COMAND/issues)
- [Submit a pull request](https://github.com/niz93/Open-TV-COMAND/pulls)
- [Download the latest release](https://github.com/niz93/Open-TV-COMAND/releases/latest)

When reporting hardware compatibility or technical issues, please include the head unit part number, hardware and software versions, and relevant CAN bus logs whenever possible.

## License

Open-TV-COMAND is free software, licensed under the **GNU General Public License v3.0 or later** (`GPL-3.0-or-later`). See [LICENSE](LICENSE) for the full text.

Under section 7(b) of the GPL, [NOTICE](NOTICE) adds one term: works based on Open-TV-COMAND, including ports to other languages, keep the attribution "Based on Open-TV-COMAND by Mitsuk Nickita".

Copyright (C) 2026 Mitsuk Nickita

You are free to use, study, share, and modify Open-TV-COMAND. If you distribute it or a modified version, you must pass on the same freedoms and make the corresponding source available under the GPL. It comes with NO WARRANTY, to the extent permitted by law.

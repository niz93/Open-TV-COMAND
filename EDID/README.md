# EDID for SHARP LQ5AW136 in COMAND 2.0 / 2.5

  

These EDID profiles provide pixel-accurate video timings for the COMAND 2 display via its RGBS TV input. 


<p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/CP_on_COMAND.jpg" alt="CP on COMAND" width="70%" />
</p>

  
  <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%201.jpg" width="70%" />
</p>
    <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%202.jpg" width="70%" />
</p>
 <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%203.jpg" width="70%" />
</p>
<p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%204.jpg" width="70%" />
</p>
<p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%205.jpg" width="70%" />
</p>
<p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%206.jpg" width="70%" />
</p>
<p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%207.jpg" width="70%" />
</p>
<p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/EDID%20test%208.jpg" width="70%" />
</p>


## Why use 230p or 460i?

  

The LQ5AW136 has a native resolution of 320×234 pixels. The COMAND bezel obscures approximately one pixel on each horizontal edge and two pixels on each vertical edge, resulting in a visible image area of 318×230 pixels.

For the full active display area, use the 234p or 468i modes.


The original TV tuner uses a 460-line interlaced video signal. However, interlacing can cause flickering, so the 230p progressive mode is preferable.

  

However, the 230p uses too low a pixel clock and not all video adapters can work with this resolution. Read the solutions below.

  

## HSync/VSync to Composite Sync

  

Use **ONLY** "AND" logic to combine HSync and VSync into composite sync (CSync).

  

Other sync-combining methods may work, but they can cause image positioning issues that require manual timing adjustments.

  

VGA-to-COMAND wiring diagram:

  <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/hv-s.jpg" alt="VGA - COMAND scheme" width="70%" />
</p>
  

You need:

  

0) HDMI-VGA adapters

1) VGA D-SUB 15HDP Female connector (DS1035-15F)

2) D-SUB 9P housing (DS1047-09-M2L-N)

3) 10kOm Resistor (any hole-mounted resistor)

4) NPN transistor (2n3904)

5) A0345457528 (connector for COMAND) (if you have a phone or CD changer installed, it is already in the car, otherwise you need to buy)

6) 5 pieces Nano MQS (2-1703930-1)

  
  

## HDMI-to-VGA adapter compatibility

  

EDID profiles for VGA panels whose pixel clock is below HDMI's 25 MHz minimum, which means they cannot be driven over HDMI as-is.

  

Some VGA adapters can work without problems, but only if the video core supports it. But some may not work as is, even if the video core provides frame generation.

  

on some adapters it is possible to work without additional manipulations with the correct EDID:

  

1) AG6200 - works well 230p and 460i without the patch

2) MS9291/MS9292 - works only with the patch

3) MX9291/MX9292 - works well 230p and 460i without the patch

4) ICNM7301 - - works only with the patch

5) ... if you know the adapters that are working and not working with the patch, write to me.

  
  

## 	Patch for Raspberry Pi VC4 KMS

  

For Raspberry Pi, you can multiply the frequency by pixels, [read more](https://github.com/f-io/LIVI/tree/main/assets/displays "read more")

  
  

## 	How to override the EDID

  

1) There is an EEPROM inside the adapter, but as a rule they are protected from overwriting, however, you can try using [EDID-DisplayID-Writer](https://www.monitortests.com/forum/Thread-EDID-DisplayID-Writer "EDID-DisplayID-Writer")

  

2) 	You can override the EDID using the patch (read above)

  

3) 	You can manually override the EDID.


```
sudo mkdir -p /lib/firmware/edid

sudo wget -O /lib/firmware/edid/Mercedes_COMAND2_LQ5AW136_320_234_four_detailed_mode.edid \
https://raw.githubusercontent.com/niz93/Open-TV-COMAND/main/EDID/Mercedes_COMAND2_LQ5AW136_320_234_four_detailed_mode.edid
```
  


`sudo nano /boot/firmware/cmdline.txt`
  

Append the following parameter to the existing line:
	
`drm.edid_firmware=HDMI-A-1:edid/Mercedes_COMAND2_LQ5AW136_320_234_four_detailed_mode.edid,HDMI-A-2:edid/Mercedes_COMAND2_LQ5AW136_320_234_four_detailed_mode.edid`

  
```
sudo update-initramfs -u -k all
sync
sudo reboot
```
  
  

4) You can instal external i2c eeprom an write EDID with EDID-DisplayID-Writer

   <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/i2c_hdmi.jpg" alt="external i2c eeprom" width="70%" />
</p>
  

## Profiles

| Single-mode file | Actual mode | Pixel clock |
|---|---|---:|
| `Mercedes_COMAND2_LQ5AW136_320_230p_60Hz.edid` | 318x230p @ 59.109 Hz | 6.10 MHz |
| `Mercedes_COMAND2_LQ5AW136_320_234p_60Hz.edid` | 320x234p @ 59.109 Hz | 6.10 MHz |
| `Mercedes_COMAND2_LQ5AW136_640_460i_30Hz.edid` | 636x460i @ 29.497 frames/s (58.994 fields/s) | 12.20 MHz |
| `Mercedes_COMAND2_LQ5AW136_640_468i_30Hz.edid` | 640x468i @ 29.497 frames/s (58.994 fields/s) | 12.20 MHz |

The two existing cropped-profile filenames are retained for compatibility. All four single-mode profiles are derived from the verified combined EDID and retain its color data and white transfer curve. The individual files have not yet been tested on hardware.

`Mercedes_COMAND2_LQ5AW136_320_234_four_detailed_mode.edid`

The combined EDID exposes all four modes simultaneously. For real use with COMAND, it is recommended to use 118x230p. The largest mode (640x468i) is preferred to avoid the mode-size limit observed on the tested LIVI-patched VC4 driver. Interlaced modes use base EDID detailed timing descriptors; progressive modes use DisplayID Type 1 timings. The measured color data and 51-point white transfer curve are retained.

| Parameter | #1 640x468i (preferred) | #2 636x460i | #3 320x234p | #4 318x230p |
|---|---:|---:|---:|---:|
| Visible image area | full | cropped | full | cropped |
| Pixel clock, MHz | 12.20 | 12.20 | 6.10 | 6.10 |
| Hactive | 640 | 636 | 320 | 318 |
| HFP | 18 | 20 | 9 | 10 |
| HSync | 58 | 58 | 29 | 29 |
| HBP | 84 | 86 | 42 | 43 |
| Htotal | 800 | 800 | 400 | 400 |
| Vactive | 468 | 460 | 234 | 230 |
| VFP | 8 | 12 | 4 | 6 |
| VSync | 2 | 2 | 1 | 1 |
| VBP | 39 | 43 | 19 | 21 |
| Vtotal | 517 | 517 | 258 | 258 |
| HSync, Hz | 15250 | 15250 | 15250 | 15250 |
| Frame frequency, Hz | 29.4971 | 29.4971 | 59.1085 | 59.1085 |
| Field frequency, Hz | 58.9942 | 58.9942 | - | - |
| Polarity H/V | -/- | -/- | -/- | -/- |


To list the available modes:

```bash
modetest -M vc4 -c
cat /sys/class/drm/card*-HDMI-A-1/modes
```

## Pixel alignment test

`comand-display-test.py` generates a pixel alignment chart and displays it directly through Linux DRM/KMS using libdrm and a dumb framebuffer. It discovers connected displays and available modes dynamically. No LIVI dependency or service management is built in.

```bash
sudo apt install python3-pil libdrm2
sudo python3 comand-display-test.py
```

Select a display and video mode interactively. Stop any application holding DRM master manually before testing (for example, LIVI). Press Ctrl+C to exit; the script attempts to restore the previous CRTC mode and framebuffer.

```bash
python3 comand-display-test.py --list-modes
sudo python3 comand-display-test.py --connector HDMI-A-1 --mode 318x230
sudo python3 comand-display-test.py --mode 640x468i --step 2
python3 comand-display-test.py --size 800x480 --png test.png
```

Requires a DRM driver supporting legacy modesetting and dumb buffers. Mode enumeration and offline PNG generation were verified on Raspberry Pi 5

## Color correction

This display has poor shadow detail reproduction, which leads to significant color distortions. Simple gamma correction does not solve the problem: restoring shadow tones results in distortions of 	midtones and highlights.
Using Spyder4, I generated an ICC profile to correct the hues and interactions between RGB channels. All luminance values are black-level-subtracted and normalized to the measured white level.


The main problem with the display is:
A significant loss of luminance in the shadow region has been confirmed..
Without correction, the display reproduces dark areas of the image significantly darker than the sRGB specification allows.


Sharp LQ5AW136 _Digital correction and display response
  <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/Sharp%20LQ5AW136%20_Digital%20correction%20and%20display%20response.png" alt="Sharp LQ5AW136 _Digital correction and display response" width="70%" />
</p>


Oscilloscope measurements of the HDMI-to-VGA adapter showed a nearly linear RGB output response during stable measurements. No significant clipping of low RGB levels was observed. The substantial loss of shadow detail is therefore most likely attributable to the downstream COMAND display electronics and LCD response rather than to the tested adapter.


### ICC profile implementation

The supplied ICC profile is an RGB-to-RGB ICC v4
DeviceLink profile using a 33×33×33 3D color lookup
table (CLUT).

It transforms sRGB-encoded input values into corrected
native RGB values for the COMAND display while
preserving the original black and white endpoints.

The profile must be applied explicitly by a compatible
rendering pipeline or color management engine.

It is not a conventional monitor characterization
profile.

When using the ICC profile, any additional EDID-based
transfer curve compensation must be disabled to avoid
double correction.

`Mercedes_COMAND2_LQ5AW136.icc` 

|RGB|	sRGB reference|	Without correction|	With ICC correction|
|-----|--------|--------|--------|
|8|		0,243%|	0,034%|		0,251%|
|16|	0,518%|	0,074%|		0,510%|
|24|	0,913%|	0,135%|		0,920%|
|32|	1,444%|	0,207%|		1,422%|
|48|	2,956%|	0,457%|		2,949%|
|64|	5,127%|	1,013%|		5,154%|
|128|	21,586%|17,916%|		21,420%|

Without compensation, grayscale levels 8–32 produce only about one-seventh of the expected sRGB luminance above the black level.
This is precisely what explains the poor visibility of the map’s details, dark backgrounds, and interface elements.


Examples of grayscale conversion:

|Original RGB|	RGB after ICC|
|-----|--------|
|0|	0|
|1|	4|
|4|18|
|8|36|
|16|50|
|24|62|
|32|71|
|255|255|

Without correction
  <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/without%20ICC.jpeg" alt="without correction" width="70%" />
</p>

With ICC correction
  <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/with%20ICC.jpeg" alt="with correction" width="70%" />
</p>

ICC correction performance:
- 	The mean CIEDE2000 color error (ΔE00) was reduced by 63.4% compared to the image without compensation.
- The shadow luminance RMSE was reduced by a factor of approximately 48.5 compared to the uncorrected state.
- Improvement compared to the absence of compensation was achieved for 125 out of 130 test patches.

ICC is particularly beneficial for mixed interface colors, where a single general brightness curve is insufficient.


The calibration dataset contains 2,059 measurements,
including 1,717 unique RGB test patches.

The correction was independently validated using
450 additional physical measurements.

The ICC profile was developed for the tested COMAND
display in dark conditions with Full-range RGB input (0–255).


##  Color gamut vs sRGB

The graph is based on actual Spyder4 measurements without compensation. The measured coverage is 54.8% sRGB in the CIE 1931 xy space, without subtracting the black level.

 <p align="center">
  <img src="https://github.com/niz93/Open-TV-COMAND/blob/main/pic/Sharp%20LQ5AW136%20%20Color%20gamut%20vs%20sRGB.png" alt="Color gamut vs sRGB" width="70%" />
</p>

This is a rather narrow color gamut, even for a standard SDR display.

Color correction improves color accuracy within the physical limitations of the display but does not expand its native color gamut or contrast ratio.

## Primary color and white point chromaticities


|Color|	Sharp x|Sharp y|sRGB x|sRGB y|
|-----|--------|--------|--------|--------|
|🔴 Red|	0.5439|	0.3359|	0.6400|	0.3300|
|🟢 Green|	0.3036|	0.5372|	0.3000|	0.6000|
|🔵 Blue| 0.1516| 0.1381| 0.1500| 0.0600|
|⚪ White| 0.3018| 0.3370| 0.3127| 0.3290|


Key color reproduction limitations:

- Red — insufficiently saturated, shifted towards orange.
- Green — insufficiently saturated.
- Blue — significantly shifted towards cyan.
- The measured white point is slightly cooler than D65.

The contrast ratio under the studied conditions is approximately 77:1.
# COMAND dark ICC link R3
Experimental RGB-to-RGB ICC v4 device-link, sRGB encoded input -> native COMAND drive.
It is NOT a normal display characterization profile: retain the original Argyll
COMAND-final-lut.icc separately. Apply this link exactly once, with EDID
compensation at 0%. Native black and white are fixed; native neutral hue is
preserved, and luminance follows black-relative sRGB. Saturated out-of-gamut
colors are approximated by a weighted Lab objective. No full D65 white-point
calibration is promised. The model uses 1717 optical samples normalized to Y=100
from the Pi's full dark campaign (2059 total including controls). The 54-point
holdout evaluates the forward model, not the physical inverse correction.
The final fit includes all measurements. 3D correction is smoothed around gamut
boundaries, taking care not to smooth away the neutral axis.

Offline predictions (not physical verification): gray and shadow luminance RMSE
2.9598->0.1314 and 0.8429->0.0180 percent of full-scale luminance. Mixed test
3000 random RGB: Lab76 mean 14.525->9.045; p95 34.596->34.076. Absolute error
remains large for out-of-gamut saturated colors. Holdout forward prediction
Lab76 mean 0.358, max 1.393, Y RMSE 0.237 percentage points. Gray 217 unique
drives out of 256 (limitations of 8-bit output); all 130 validation targets
have distinct RGB drives. Black 0,0,0; white 255,255,255, zero negative luminance
steps in the modeled gray ramp. This candidate is qualified for a physical trial
only, not verified or ready to install system-wide.

Run on the Pi with Spyder4 fixed, HU awake and covered, R6 EDID active at 0%:
COMAND_ICC=/home/pi/COMAND-dark-preserving-33.icc \
COMAND_ICC_SHA=f15cecd12845c5286238e5bff616327e041c5789e9fa9ce37549951b50cd6e3e \
python3 ~/comand-icc-link-validate.py run validate --strength 0 --output ~/COMAND-ICC-DARK-LINK-R3 --yes

150 measurements in 5 resumable blocks: 130 targets, 20 black/white controls.
The renderer is unchanged; correction happens in the patch callback. The
compositor is not modified. No privileged commands are required. The same
command resumes accepted blocks. The actual input and emitted RGB values are
stored separately. The active EDID, mode, service, renderer, profile SHA, and
instrument are checked. Do not start a parallel test on this display.

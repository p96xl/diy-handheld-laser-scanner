#!/bin/sh
# Scanner settings for the innomaker U20CAM-9281M (OV9281, Sonix bridge). Reset on unplug: run after plugging in.
#   tools/camsetup.sh [/dev/videoN] [exposure in 0.1 ms units, default 20 = 2 ms]
D=${1:-/dev/video0}; E=${2:-20}
v4l2-ctl -d "$D" -c auto_exposure=1 -c exposure_time_absolute="$E" -c exposure_dynamic_framerate=0 \
  -c sharpness=0 -c backlight_compensation=0 -c power_line_frequency=0 -c gain=0 -c gamma=100 -c contrast=32 -c brightness=0
v4l2-ctl -d "$D" -C auto_exposure,exposure_time_absolute,sharpness,gain
# MJPEG 1280x800@120: quality ramps up over ~0.3 s to ~q90 (quant 3) - discard the first ~40 frames of every stream.

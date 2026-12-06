#!/bin/bash
# rebuilds every poster figure into out/ (svg for the designer + png preview)
cd "$(dirname "$0")"
python3 lap_sim.py && python3 fig_laps.py && python3 fig_2d_time.py && python3 fig_blocks.py \
  && python3 fig_track.py && python3 fig_timeline.py && python3 fig_icons.py

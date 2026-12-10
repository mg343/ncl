# tracking

Planned: an overhead-camera tracker that scores every run independently of the controller. An ArUco marker on the car's roof gives position and heading per frame (OpenCV); a homography from ≥4 tape-measured floor points maps pixels to meters, with lens distortion calibrated once from a checkerboard, and fixed floor markers detect if the camera moved. From the tracked path it will compute per-lap RMS cross-track error against the figure-8, lap time, and lap-to-lap spread. The camera rig must be rigid (e.g. four rods converging on the camera). Things to watch: frame rate (30 fps at 2 m/s is about 7 cm between frames, so use 60 fps at speed), marker height parallax, glare, and syncing with onboard logs through a shared start event. Not started yet (no car).

12/09: started
- `track_video.py run.mov` -> car path, cross track error vs the 8, per lap rms + lap time (`run_track.csv` / `.png`)
- car marker id 0 on the roof (top edge = forward, centered over the 4 wheels), floor markers 1-4 at known spots around the track (`FLOOR`, inches from the center of the X)
- marker height is corrected for (set `CAM_H`, `MARK_H`), nearest point search stays near the last one so it doesnt jump branches at the crossing
- checked on a made up video (straight down, 2.7 mm/px, 2 laps w/ a known 10 mm weave): position 0.7 mm rms, heading 0.7 deg rms, weave came back 7.0 mm rms = right
- `make_markers.py` -> `markers/marker_0..4.png`, one per page, print at 100%
- cam plan: iphone 16, 4K60 (0.8 mm/px over 3 m), main lens needs ~2.65 m up to see the whole track area, ultra wide ~1.35 m
- todo: lens cal (checkerboard), rig, first real video

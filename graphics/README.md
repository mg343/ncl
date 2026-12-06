# graphics

poster figures. `./make_all.sh` rebuilds all of them into `out/` (svg w/ editable text for the designer + 300 dpi png). colors/fonts in `style.py`: columbia navy / dark blue / light blue, feedback = gray, ilc = dark blue, lstr = navy dashed, disturbance = amber

| file | poster id | what |
|---|---|---|
| `fig_icons_repetition` (+ `icon_*`) | IMG-ICONS-REPETITION | 5 icons: welding robot, pick and place, disk drive head, warehouse robot, free throw |
| `fig_laps_feedback` | IMG-FIG-LAPS-FEEDBACK | cross track error along the lap, laps 1-10 overlaid, pure pursuit only. all on top of each other |
| `fig_laps_ilc` | (companion) | same w/ ilc, laps 1/2/3/5/10 getting smaller |
| `fig_2d_time` | IMG-FIG-2D-TIME | lap x time step grid, memory arrow, ilc update |
| `fig_blocks` (+ `fig_block_*`) | IMG-FIG-BLOCKS | feedback / ilc / lstr block diagrams |
| `fig_timeline` | timeline strip | 1973 str, 1984 ilc, 1993 lstr, 1997 secant, now |
| `fig_track_diagram` | (companion to IMG-TRACK) | figure 8 drawing: centerline, corridor, start O + direction, rough strip |
| `fig_replay` | IMG-FIG-REPLAY | open loop replay of the lap voltages in our sim |
| `fig_rms_laps` | IMG-FIG-RMS-LAPS | rms per lap, feedback vs ilc, new disturbance at lap 21. "simulation, illustrative" |

`lap_sim.py` = the sim behind the lap figs: kinematic diff drive at 30 Hz w/ wheel lag, pure pursuit (0.35 m lookahead, 0.4 m/s), ilc on the turn rate per 1 cm of track (`u_{j+1}(i) = Q[u_j(i) - L e_j(i+d)]`, L 3.0, d 0.3 m, Q = 15 cm moving avg). disturbance = right side 10% weaker from lap 21. car model isnt matched yet so its illustrative

not here yet:
- IMG-FIG-PIPELINE: needs frames from the real car
- IMG-QR-VIDEO: needs the video link first
- IMG-ROVER / IMG-TRACK callouts: on the photos, designer adds them

`out/` is git ignored (the track figs use the track file from the sim config folder)

# IMG-FIG-LAPS-FEEDBACK: cross track error along the lap, laps 1-10 on top of each other, feedback only
# + IMG-FIG-LAPS-ILC (companion): same w/ ilc, laps fading in as it learns
# + IMG-FIG-RMS-LAPS: rms per lap (log y), feedback vs ilc, disturbance switched on mid session
# needs out/lap_sim.npz from lap_sim.py

import numpy as np
import matplotlib.pyplot as plt
from style import *

d = np.load(os.path.join(OUT, 'lap_sim.npz'))
s, fb, il, dl = d['s'], d['fb']*1000, d['ilc']*1000, int(d['dist_lap'])
rms = lambda E: np.sqrt(np.mean(E**2, axis=1))

# feedback, laps 1-10
fig, ax = plt.subplots(figsize=(7, 5))
for k in range(10):
    ax.plot(s, fb[k], color=GRAY, lw=1.2, alpha=0.6)
ax.axhline(0, color=TEXT, lw=0.8)
ax.set_xlabel('position along the lap [m]')
ax.set_ylabel('cross-track error [mm]')
ax.set_xlim(0, s[-1])
ax.set_title('feedback only: laps 1-10 drawn, all on top of each other', color=GRAY, fontsize=14, loc='left')
ax.text(0.98, 0.02, 'simulation', transform=ax.transAxes, ha='right', va='bottom', color=GRAY, fontsize=11, style='italic')
save(fig, 'fig_laps_feedback')

# ilc, laps 1, 2, 3, 5, 10, light -> dark
fig, ax = plt.subplots(figsize=(7, 5))
sel = [0, 1, 2, 4, 9]
for n, k in enumerate(sel):
    a = 0.25 + 0.75*n/(len(sel) - 1)
    ax.plot(s, il[k], color=BLUE, lw=1.4, alpha=a, label='lap %d' % (k + 1))
ax.axhline(0, color=TEXT, lw=0.8)
ax.set_xlabel('position along the lap [m]')
ax.set_ylabel('cross-track error [mm]')
ax.set_xlim(0, s[-1])
ax.set_ylim(fb[:10].min()*1.1, fb[:10].max()*1.1)   # same scale as the feedback one
ax.set_title('feedback + ILC: error shrinks lap after lap', color=BLUE, fontsize=14, loc='left')
ax.legend(loc='lower center', bbox_to_anchor=(0.5, -0.32), fontsize=12, ncol=5, handlelength=1.2, columnspacing=0.8)
ax.text(0.98, 0.02, 'simulation', transform=ax.transAxes, ha='right', va='bottom', color=GRAY, fontsize=11, style='italic')
save(fig, 'fig_laps_ilc')

# rms vs lap
fig, ax = plt.subplots(figsize=(7, 5))
lap = np.arange(1, len(fb) + 1)
ax.axvline(dl - 0.5, color=AMBER, lw=2)
ax.text(dl - 0.2, 0.97, 'new disturbance\n(right side 10% weaker)', transform=ax.get_xaxis_transform(), color=AMBER, va='top', fontsize=12)
ax.semilogy(lap, rms(fb), 'o-', color=GRAY, ms=4, lw=1.5, label='feedback only (pure pursuit)')
ax.semilogy(lap, rms(il), 'o-', color=BLUE, ms=4, lw=1.8, label='feedback + ILC')
ax.set_xlabel('lap')
ax.set_ylabel('RMS cross-track error [mm]')
ax.set_xlim(0.5, len(fb) + 0.5)
ax.set_yticks([2, 5, 10, 20, 40]); ax.set_yticklabels(['2', '5', '10', '20', '40'])
ax.set_ylim(2, 50)
ax.legend(loc='lower left', fontsize=12)
ax.text(0.98, 0.02, 'simulation, illustrative', transform=ax.transAxes, ha='right', va='bottom', color=GRAY, fontsize=11, style='italic')
save(fig, 'fig_rms_laps')
print('rms feedback lap 1-10 %.1f mm, ilc lap 1 -> 20: %.1f -> %.1f mm, after disturbance %.1f -> %.1f (lap %d)' % (rms(fb)[:10].mean(), rms(il)[0], rms(il)[dl - 2], rms(il)[dl - 1], rms(il)[-1], len(il)))

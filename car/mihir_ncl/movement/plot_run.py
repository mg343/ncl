# plots a follow_tape.py log: path from odom + cross track error vs distance along the lap, laps on top of each other
# python3 plot_run.py logs/run_xxxx.csv   (no arg = newest log). saves the png next to the csv
# laps: a lap ends when the car comes back near where it started (pos + heading), after > MIN_LAP m
# odom drifts, if it misses laps set LAP=<lap length m> to just cut every LAP m instead
# feedback only (pure pursuit) -> laps should look the same every time. thats what ilc is supposed to fix

import sys, os, glob
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

NEAR = 0.3        # [m] back at the start if within this
NEAR_TH = 45      # [deg] and pointing the same way (the crossing is passed twice per lap, different headings)
MIN_LAP = 2.0     # [m]

fn = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', 'run_*.csv')), key=os.path.getmtime)
D = np.genfromtxt(fn, delimiter=',', names=True)
D = D[D['going'] == 1]
if len(D) < 10:
    sys.exit('not enough driving in ' + fn)
x, y, th, e = D['x'], D['y'], D['th'], D['cte']
s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]   # distance driven

# split into laps
cuts = [0]
if 'LAP' in os.environ:
    L = float(os.environ['LAP'])
    cuts += [int(np.searchsorted(s, L*k)) for k in range(1, int(s[-1]/L) + 1)]
else:
    near = (np.hypot(x - x[0], y - y[0]) < NEAR) & (abs(np.angle(np.exp(1j*(th - th[0])))) < np.radians(NEAR_TH))
    i = 1
    while i < len(s):
        if near[i] and s[i] - s[cuts[-1]] > MIN_LAP:
            j = i
            while j + 1 < len(s) and near[j + 1]:
                j += 1
            k = i + np.argmin(np.hypot(x[i:j+1] - x[0], y[i:j+1] - y[0]))   # closest pass to the start
            cuts.append(k)
            i = j + 1
        else:
            i += 1
laps = [(cuts[k], cuts[k+1]) for k in range(len(cuts) - 1)]
print(fn)
print('driven %.1f m, %d full laps' % (s[-1], len(laps)))
rms = []
for k, (a, b) in enumerate(laps):
    ek = e[a:b][~np.isnan(e[a:b])]
    rms.append(np.sqrt(np.mean(ek**2)))
    print('lap %2d: %.2f m  %.1f s  cte rms %.1f mm  max %.1f mm' % (k + 1, s[b] - s[a], D['t'][b] - D['t'][a], rms[-1]*1000, abs(ek).max()*1000))

fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
ax[0].plot(x, y, lw=0.8)
ax[0].plot(x[0], y[0], 'ko')
ax[0].set_aspect('equal'); ax[0].set_title('odom path (drifts)'); ax[0].set_xlabel('x [m]'); ax[0].set_ylabel('y [m]')
cm = plt.cm.viridis(np.linspace(0, 1, max(len(laps), 1)))
for k, (a, b) in enumerate(laps):
    ax[1].plot(s[a:b] - s[a], e[a:b]*1000, color=cm[k], lw=0.8, label='lap %d' % (k + 1))
if not laps:
    ax[1].plot(s, e*1000, lw=0.8)
ax[1].set_xlabel('distance along lap [m]'); ax[1].set_ylabel('cross track error [mm]'); ax[1].set_title('error along the lap, laps overlaid')
if 0 < len(laps) <= 10:
    ax[1].legend(fontsize=7)
ax[2].plot(np.arange(1, len(rms) + 1), np.array(rms)*1000, 'o-')
ax[2].set_xlabel('lap'); ax[2].set_ylabel('cte rms [mm]'); ax[2].set_title('rms per lap'); ax[2].set_ylim(bottom=0)
for a in ax:
    a.grid(alpha=0.3)
plt.tight_layout()
out = fn.replace('.csv', '.png')
plt.savefig(out, dpi=110)
print('saved', out)

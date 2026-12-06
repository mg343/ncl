# IMG-FIG-2D-TIME: the two time axes of ilc. k = step within a lap (across), j = lap (down)
# arrow from lap j's error row to lap j+1's input row = "memory"

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from style import *

NK = 10
fig, ax = plt.subplots(figsize=(8, 6.4))
ax.set_xlim(-3.6, NK + 1.2); ax.set_ylim(-0.6, 7.6); ax.axis('off'); ax.invert_yaxis()

rows = [('lap j', 'input $u_j(k)$', 'u', 1.0), ('lap j', 'error $e_j(k)$', 'e', 2.0),
        ('lap j+1', 'input $u_{j+1}(k)$', 'u', 4.2), ('lap j+1', 'error $e_{j+1}(k)$', 'e', 5.2)]
rng = np.random.default_rng(3)
err_j = np.sin(np.linspace(0, 2.6*np.pi, NK))*0.8
for lap, lab, kind, y in rows:
    for k in range(NK):
        if kind == 'u':
            fc = LIGHT
        else:
            mag = abs(err_j[k])*(1.0 if lap == 'lap j' else 0.45)
            fc = plt.cm.Greys(0.15 + 0.6*mag)
        ax.add_patch(FancyBboxPatch((k + 0.06, y - 0.36), 0.88, 0.72, boxstyle='round,pad=0,rounding_size=0.08', fc=fc, ec='white', lw=1.5))
    ax.text(-0.15, y, lab, ha='right', va='center', fontsize=14)
for lap, y in (('lap j', 1.5), ('lap j+1', 4.7)):
    ax.text(-3.55, y, lap, ha='left', va='center', fontsize=15, fontweight='bold', color=NAVY)

# k axis
ax.annotate('', xy=(NK + 0.1, -0.2), xytext=(0, -0.2), arrowprops=dict(arrowstyle='->', color=TEXT, lw=1.5))
ax.text(NK/2, -0.45, 'time step $k$ within one lap', ha='center', va='bottom', fontsize=14)
# j axis
ax.annotate('', xy=(NK + 0.7, 6.4), xytext=(NK + 0.7, 0.6), arrowprops=dict(arrowstyle='->', color=TEXT, lw=1.5))
ax.text(NK + 0.95, 3.5, 'lap $j$', rotation=-90, ha='center', va='center', fontsize=14)

# memory arrows: e_j(k+1) -> u_{j+1}(k)
for k in (2, 6):
    a = FancyArrowPatch((k + 1.5, 2.36), (k + 0.5, 3.84), connectionstyle='arc3,rad=0.25', arrowstyle='-|>', mutation_scale=18, color=BLUE, lw=2.2)
    ax.add_patch(a)
ax.text(5.1, 3.1, 'memory', color=BLUE, fontsize=15, fontweight='bold', ha='center', va='center',
        bbox=dict(fc='white', ec='none', pad=2))
ax.text(NK/2, 6.35, r'$u_{j+1}(k) = u_j(k) + L\,e_j(k+1)$', ha='center', va='center', fontsize=19,
        bbox=dict(boxstyle='round,pad=0.4', fc=LIGHT + '66', ec='none'))
ax.text(NK/2, 7.2, "darker = bigger error. next lap's error row is lighter", ha='center', va='center', fontsize=12, color=GRAY, style='italic')
save(fig, 'fig_2d_time')

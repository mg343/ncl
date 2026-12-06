# timeline strip for section 4: 1973 str -> 1984 ilc -> 1993 lstr -> 1997 secant -> now
# last label: generic until beigi confirms how to name his new controller on the poster

import matplotlib.pyplot as plt
from style import *

EV = [('1973', 'Self-tuning\nregulator', 'Åström & Wittenmark', GRAY),
      ('1984', 'Iterative learning\ncontrol', 'Arimoto, Kawamura\n& Miyazaki', BLUE),
      ('1993', 'Learning\nself-tuning\nregulator', 'Li, Beigi et al.', NAVY),
      ('1997', 'Learning-adaptive\ncontrol, generalized\nsecant method', 'Beigi', NAVY),
      ('now', 'Learning control\non hardware', 'this work', AMBER)]

fig, ax = plt.subplots(figsize=(14, 3.2))
ax.set_xlim(-0.6, len(EV) - 0.4); ax.set_ylim(-1.9, 1.3); ax.axis('off')
ax.plot([-0.4, len(EV) - 0.6], [0, 0], color=NAVY, lw=4, solid_capstyle='round')
for i, (yr, what, who, c) in enumerate(EV):
    ax.plot(i, 0, 'o', ms=18, color=c, mec='white', mew=3, zorder=3)
    ax.text(i, 0.42, yr, ha='center', va='bottom', fontsize=20, fontweight='bold', color=c)
    ax.text(i, -0.35, what, ha='center', va='top', fontsize=14, color=TEXT)
    ax.text(i, -1.45, who, ha='center', va='top', fontsize=11.5, color=GRAY, style='italic')
save(fig, 'fig_timeline')

# poster look for every figure: columbia colors, fonts, square svg + png
# feedback = gray, ilc = dark blue, lstr = navy dashed, disturbance = amber (same in every fig)

import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

NAVY = '#012169'
BLUE = '#1D4F91'
LIGHT = '#B9D9EB'
PANEL = '#F2F4F7'
TEXT = '#1A1A1A'
GRAY = '#7F7F7F'
AMBER = '#E08A00'

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
TRACK = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'mini-rover_sim_config', 'data', 'track_centerline.csv')

plt.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Helvetica Neue', 'Helvetica', 'Arial', 'DejaVu Sans'],
    'font.size': 14, 'axes.titlesize': 16, 'axes.labelsize': 15,
    'text.color': TEXT, 'axes.labelcolor': TEXT, 'xtick.color': TEXT, 'ytick.color': TEXT,
    'axes.edgecolor': GRAY, 'axes.linewidth': 1.0,
    'axes.spines.top': False, 'axes.spines.right': False,
    'axes.grid': True, 'grid.color': '#DDDDDD', 'grid.linewidth': 0.8,
    'legend.frameon': False, 'svg.fonttype': 'none',   # keep text as text in the svg so the designer can edit it
    'mathtext.fontset': 'stix',
})


def save(fig, name):
    os.makedirs(OUT, exist_ok=True)
    for ext in ('svg', 'png'):
        fig.savefig(os.path.join(OUT, name + '.' + ext), dpi=300, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('saved out/%s.svg + .png' % name)

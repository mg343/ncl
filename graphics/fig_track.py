# IMG-FIG-REPLAY: open loop replay of the lap voltages (our sim) vs the centerline, corridor light gray, rough strip amber
# IMG-TRACK-DIAGRAM: clean drawing of the track (companion to the overhead photo): centerline, corridor, start O + direction, rough strip
# both read the track from the sim config folder (git ignored)

import sys, os
import numpy as np
import matplotlib.pyplot as plt
from style import *

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim'))
c = np.genfromtxt(TRACK, delimiter=',', names=True)
st = c['rough_strip'] == 1


def draw_track(ax):
    from matplotlib.collections import PolyCollection
    Lx, Ly, Rx, Ry = c['left_edge_x_m'], c['left_edge_y_m'], c['right_edge_x_m'], c['right_edge_y_m']
    q = [[(Lx[i], Ly[i]), (Lx[i-1], Ly[i-1]), (Rx[i-1], Ry[i-1]), (Rx[i], Ry[i])] for i in range(len(Lx))]   # band between the edges
    ax.add_collection(PolyCollection(q, facecolor='#E6E6E6', edgecolor='#E6E6E6', lw=0.3, zorder=0))
    ax.plot(c['left_edge_x_m'], c['left_edge_y_m'], color='#BBBBBB', lw=1)
    ax.plot(c['right_edge_x_m'], c['right_edge_y_m'], color='#BBBBBB', lw=1)
    ax.plot(c['x_m'], c['y_m'], color=TEXT, lw=1.3, ls='--', label='centerline')
    ax.plot(c['x_m'][st], c['y_m'][st], color=AMBER, lw=9, alpha=0.8, solid_capstyle='butt', label='rough strip')
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.grid(False)


# track diagram
fig, ax = plt.subplots(figsize=(9, 5))
draw_track(ax)
hw = np.hypot(c['left_edge_x_m'][0] - c['x_m'][0], c['left_edge_y_m'][0] - c['y_m'][0])
ax.plot([], [], color='#E6E6E6', lw=8, label='corridor ±%.2f m' % hw)
ax.plot(0, 0, 'o', color=NAVY, ms=10, zorder=5)
ax.text(0.0, -0.13, 'O', fontsize=18, fontweight='bold', color=NAVY, ha='center')
th = c['heading_rad'][0]
ax.annotate('', xy=(0.32*np.cos(th), 0.32*np.sin(th)), xytext=(0, 0), arrowprops=dict(arrowstyle='-|>', color=NAVY, lw=2.5, mutation_scale=20))
ax.text(0.33*np.cos(th) + 0.04, 0.33*np.sin(th) - 0.06, 'start, %.1f°' % np.degrees(th), color=NAVY, fontsize=13, va='top')
ax.text(0, -0.62, 'lap %.2f m, %.1f m tip to tip' % (c['s_m'][-1] + np.hypot(c['x_m'][0] - c['x_m'][-1], c['y_m'][0] - c['y_m'][-1]), np.ptp(c['x_m'])), ha='center', fontsize=12, color=GRAY)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.18), ncol=3, fontsize=12)
ax.set_ylim(-0.68, 0.62)
save(fig, 'fig_track_diagram')

# replay
import rover_open_loop as rol
ref, xs, ys, err, off = rol.replay(0.5)
fig, ax = plt.subplots(figsize=(9, 5))
draw_track(ax)
ax.plot(xs, ys, color=BLUE, lw=2, label='open-loop replay (our simulation)')
ax.plot(0, 0, 'o', color=NAVY, ms=8, zorder=5)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.18), ncol=3, fontsize=12)
ax.text(0.99, 0.99, 'max %.0f mm from the centerline' % (off.max()*1000), transform=ax.transAxes, ha='right', va='top', fontsize=12, color=BLUE)
save(fig, 'fig_replay')

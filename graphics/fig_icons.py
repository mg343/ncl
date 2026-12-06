# IMG-ICONS-REPETITION: 5 flat icons, things that repeat the same task:
# robot arm welding, pick and place on a conveyor, disk drive head, warehouse robot on a fixed route, free throw
# navy on white, amber for the bit that repeats. one square svg each + the row

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, FancyBboxPatch, Wedge, Polygon, FancyArrowPatch
from style import *

C = NAVY


def frame(ax, label):
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.set_aspect('equal'); ax.axis('off')
    ax.text(5, -0.6, label, ha='center', va='top', fontsize=15, color=TEXT)


def arm(ax):
    frame(ax, 'welding robot')
    ax.add_patch(Rectangle((1.2, 1.0), 3.0, 0.8, fc=C))                 # base
    ax.add_patch(Circle((2.7, 2.3), 0.6, fc=C))
    ax.plot([2.7, 4.2], [2.3, 6.6], color=C, lw=14, solid_capstyle='round')   # link 1
    ax.plot([4.2, 7.4], [6.6, 5.0], color=C, lw=11, solid_capstyle='round')   # link 2
    ax.add_patch(Circle((4.2, 6.6), 0.55, fc='white', ec=C, lw=3))
    ax.plot([7.4, 7.9], [5.0, 3.2], color=C, lw=6, solid_capstyle='round')    # torch
    ax.add_patch(Rectangle((5.6, 1.0), 4.0, 1.2, fc=LIGHT, ec=C, lw=2))       # part
    for d in np.linspace(0, 2*np.pi, 8, endpoint=False):                       # spark
        ax.plot([8.0, 8.0 + 0.7*np.cos(d)], [2.6, 2.6 + 0.7*np.sin(d)], color=AMBER, lw=2)


def conveyor(ax):
    frame(ax, 'pick and place')
    ax.add_patch(FancyBboxPatch((0.6, 1.6), 8.8, 1.0, boxstyle='round,pad=0,rounding_size=0.5', fc='white', ec=C, lw=3))
    for x in (1.1, 3.0, 5.0, 7.0, 8.9):
        ax.add_patch(Circle((x, 2.1), 0.3, fc=C))
    for x in (1.6, 4.2, 6.8):
        ax.add_patch(Rectangle((x, 2.65), 1.3, 1.1, fc=LIGHT, ec=C, lw=2))
    ax.plot([5.0, 5.0], [9.0, 5.6], color=C, lw=8)                           # gantry arm
    ax.plot([3.0, 7.0], [9.0, 9.0], color=C, lw=8, solid_capstyle='round')
    ax.plot([4.5, 4.5, 5.5, 5.5], [4.6, 5.4, 5.4, 4.6], color=C, lw=5)        # gripper
    ax.annotate('', xy=(5.0, 4.2), xytext=(5.0, 5.2), arrowprops=dict(arrowstyle='-|>', color=AMBER, lw=2))


def disk(ax):
    frame(ax, 'disk drive head')
    ax.add_patch(FancyBboxPatch((0.8, 0.8), 8.4, 8.4, boxstyle='round,pad=0,rounding_size=0.6', fc='white', ec=C, lw=3))
    ax.add_patch(Circle((4.4, 5.4), 3.3, fc=LIGHT, ec=C, lw=2.5))
    for r in (2.2, 1.4):
        ax.add_patch(Circle((4.4, 5.4), r, fc='none', ec=C, lw=1, alpha=0.6))
    ax.add_patch(Circle((4.4, 5.4), 0.6, fc=C))
    ax.add_patch(Circle((7.9, 2.0), 0.6, fc=C))                                # actuator pivot
    ax.plot([7.9, 5.6], [2.0, 6.6], color=C, lw=7, solid_capstyle='round')    # arm
    ax.add_patch(Polygon([[5.3, 6.4], [5.9, 6.9], [5.5, 7.2]], fc=AMBER))       # head


def warehouse(ax):
    frame(ax, 'warehouse robot')
    t = np.linspace(0, 2*np.pi, 100)
    ax.plot(5 + 3.6*np.cos(t), 4.6 + 2.4*np.sin(t), color=C, lw=2, ls=(0, (4, 3)))   # fixed route
    for x in (1.2, 7.6):
        ax.add_patch(Rectangle((x, 7.4), 1.4, 1.8, fc=LIGHT, ec=C, lw=2))        # shelves
    ax.add_patch(FancyBboxPatch((3.6, 1.6), 2.8, 1.4, boxstyle='round,pad=0,rounding_size=0.3', fc=C))   # robot
    ax.add_patch(Rectangle((4.0, 3.0), 2.0, 1.1, fc=LIGHT, ec=C, lw=2))      # box on top
    ax.add_patch(Circle((4.2, 1.6), 0.35, fc='white', ec=C, lw=2))
    ax.add_patch(Circle((5.8, 1.6), 0.35, fc='white', ec=C, lw=2))


def freethrow(ax):
    frame(ax, 'free throw')
    ax.plot([8.6, 8.6], [0.8, 8.8], color=C, lw=5)                            # pole
    ax.add_patch(Rectangle((7.9, 7.0), 1.3, 2.2, fc='white', ec=C, lw=3))     # board
    ax.plot([6.4, 7.9], [7.3, 7.3], color=C, lw=4)                            # rim
    ax.plot([6.6, 6.9, 7.4, 7.7], [7.3, 6.3, 6.3, 7.3], color=C, lw=1.5)      # net
    x = np.linspace(1.6, 7.0, 50)
    ax.plot(x, 4.2 + 4.2*(x - 1.6)/5.4 - 0.62*(x - 1.6)*(x - 7.0)*0.55 - 1.15, color=AMBER, lw=2, ls=(0, (3, 2)))   # ball path
    ax.add_patch(Circle((1.6, 3.1), 0.55, fc=AMBER, ec=C, lw=2))             # ball
    ax.add_patch(Circle((1.0, 6.6), 0.55, fc=C))                             # player head
    ax.plot([1.0, 1.0], [6.0, 2.6], color=C, lw=7, solid_capstyle='round')
    ax.plot([1.0, 1.6], [5.4, 3.6], color=C, lw=5, solid_capstyle='round')
    ax.plot([1.0, 0.5], [2.6, 0.8], color=C, lw=6, solid_capstyle='round')
    ax.plot([1.0, 1.6], [2.6, 0.8], color=C, lw=6, solid_capstyle='round')


ALL = [(arm, 'icon_arm'), (conveyor, 'icon_conveyor'), (disk, 'icon_disk'), (warehouse, 'icon_warehouse'), (freethrow, 'icon_freethrow')]
for f, name in ALL:
    fig, ax = plt.subplots(figsize=(3, 3.4))
    f(ax)
    save(fig, name)
fig, axs = plt.subplots(1, 5, figsize=(15, 3.6))
for (f, _), ax in zip(ALL, axs):
    f(ax)
save(fig, 'fig_icons_repetition')

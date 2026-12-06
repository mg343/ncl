# IMG-FIG-BLOCKS: feedback / ILC / LSTR block diagrams, one square svg each + all three in a row
# feedback = gray, ilc = dark blue, lstr = navy dashed (poster color mapping)

import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from style import *


def box(ax, x, y, w, h, txt, ec=TEXT, fc='white', ls='-', fs=13, bold=False):
    ax.add_patch(FancyBboxPatch((x - w/2, y - h/2), w, h, boxstyle='round,pad=0,rounding_size=0.12', fc=fc, ec=ec, lw=2, ls=ls))
    ax.text(x, y, txt, ha='center', va='center', fontsize=fs, fontweight='bold' if bold else 'normal', color=TEXT)


def arrow(ax, pts, c=TEXT, lw=2, ls='-'):
    for a, b in zip(pts[:-2], pts[1:-1]):
        ax.plot([a[0], b[0]], [a[1], b[1]], color=c, lw=lw, ls=ls, solid_capstyle='round')
    ax.annotate('', xy=pts[-1], xytext=pts[-2], arrowprops=dict(arrowstyle='-|>', color=c, lw=lw, ls=ls, mutation_scale=16, shrinkA=0, shrinkB=0))


def summer(ax, x, y):
    ax.add_patch(plt.Circle((x, y), 0.22, fc='white', ec=TEXT, lw=2))
    ax.text(x, y, '+', ha='center', va='center', fontsize=14)


def base_loop(ax, title, color):
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.set_aspect('equal'); ax.axis('off')
    ax.text(5, 9.4, title, ha='center', fontsize=17, fontweight='bold', color=color)
    ax.text(0.2, 6.3, 'reference\n$y_d$', ha='left', va='center', fontsize=12)
    summer(ax, 2.2, 6.0)
    arrow(ax, [(1.3, 6.0), (1.98, 6.0)])
    box(ax, 4.3, 6.0, 2.6, 1.3, 'controller', ec=color)
    box(ax, 7.6, 6.0, 2.0, 1.3, 'rover', ec=TEXT, fc=PANEL)
    arrow(ax, [(2.42, 6.0), (3.0, 6.0)])
    arrow(ax, [(5.6, 6.0), (6.6, 6.0)])
    arrow(ax, [(8.6, 6.0), (9.8, 6.0)])
    ax.text(9.8, 6.35, '$y$', ha='right', fontsize=13)
    arrow(ax, [(9.2, 6.0), (9.2, 4.4), (2.2, 4.4), (2.2, 5.78)], c=GRAY)
    ax.text(1.75, 5.05, '−', fontsize=20, color=GRAY)


def feedback(ax):
    base_loop(ax, 'Feedback', GRAY)
    ax.text(5, 2.6, 'reacts to the error now\nsame lap, same error', ha='center', fontsize=12.5, color=GRAY, style='italic')


def ilc(ax):
    base_loop(ax, 'Iterative learning control', BLUE)
    box(ax, 5.6, 2.2, 3.6, 1.3, 'memory\n$u_j,\\ e_j$ of lap $j$', ec=BLUE, fc=LIGHT + '55')
    arrow(ax, [(9.2, 4.4), (9.2, 2.2), (7.4, 2.2)], c=BLUE)
    arrow(ax, [(3.8, 2.2), (3.3, 2.2), (3.3, 5.35)], c=BLUE)
    ax.text(3.15, 3.6, 'lap $j$+1', ha='right', fontsize=12, color=BLUE)
    ax.text(5, 0.6, 'learns between laps', ha='center', fontsize=12.5, color=BLUE, style='italic')


def lstr(ax):
    ax.set_xlim(0, 10); ax.set_ylim(0, 10); ax.set_aspect('equal'); ax.axis('off')
    ax.text(5, 9.4, 'Learning self-tuning regulator', ha='center', fontsize=17, fontweight='bold', color=NAVY)
    ax.text(0.2, 6.3, 'reference\n$y_d$', ha='left', va='center', fontsize=12)
    box(ax, 4.55, 6.0, 3.3, 1.5, 'one-step-\nahead\ncontroller', ec=NAVY, fs=11.5)
    box(ax, 7.75, 6.0, 1.7, 1.3, 'rover', ec=TEXT, fc=PANEL)
    arrow(ax, [(1.3, 6.0), (2.9, 6.0)])
    arrow(ax, [(6.2, 6.0), (6.9, 6.0)])
    arrow(ax, [(8.6, 6.0), (9.8, 6.0)])
    ax.text(9.8, 6.35, '$y$', ha='right', fontsize=13)
    box(ax, 5.6, 2.6, 6.2, 1.9, 'model estimator $\\hat\\theta(k)$\none per step $k$ of the task,\nupdated across laps', ec=NAVY, fc=LIGHT + '55', ls='--', fs=12.5)
    arrow(ax, [(9.2, 6.0), (9.2, 2.6), (8.7, 2.6)], c=NAVY, ls='--')
    arrow(ax, [(6.55, 6.0), (6.55, 4.6), (7.0, 4.6), (7.0, 3.55)], c=NAVY, ls='--')
    arrow(ax, [(3.6, 3.55), (3.6, 5.25)], c=NAVY, ls='--')
    ax.text(3.45, 4.4, '$\\hat\\theta(k)$', ha='right', fontsize=12.5, color=NAVY)
    ax.text(5, 0.6, 'learns the model at every point', ha='center', fontsize=12.5, color=NAVY, style='italic')


for f, name in ((feedback, 'fig_block_feedback'), (ilc, 'fig_block_ilc'), (lstr, 'fig_block_lstr')):
    fig, ax = plt.subplots(figsize=(5, 5))
    f(ax)
    save(fig, name)
fig, axs = plt.subplots(1, 3, figsize=(15, 5))
for f, ax in zip((feedback, ilc, lstr), axs):
    f(ax)
save(fig, 'fig_blocks')

# lap sim for the poster: rover on the figure 8, pure pursuit (feedback only) vs pure pursuit + ilc
# kinematic diff drive at 30 Hz w/ wheel speed lag (same as the car's loop rate)
# ilc = a turn rate correction per 1 cm of track, updated between laps from that lap's cross track error:
#   u_{j+1}(i) = Q[ u_j(i) - L e_j(i + d) ]
# from lap DIST_LAP on: right side 10% weaker (like mass added off center) = a new disturbance ilc hasnt seen
# saves the laps to out/lap_sim.npz, figures read that. ILLUSTRATIVE (car model not matched yet)

import numpy as np
from style import TRACK, OUT
import os

DT = 1/30.
TAU = 0.15          # wheel speed lag [s]
H = 0.12            # half track [m]
V = 0.4             # [m/s]
LD = 0.35           # pure pursuit lookahead [m]
NLAPS = 40
DIST_LAP = 21       # disturbance on from this lap (1 based)
WEAK = 0.90         # right side speed factor during the disturbance
BIN = 0.01          # [m] ilc memory resolution
L_ILC = 3.0         # learning gain [rad/s per m]
LEAD = 30           # d [bins] = 0.3 m, error ahead of where the correction acts (wheel lag + lookahead)
QW = 15             # Q filter: zero phase moving average over QW bins


def track():
    c = np.genfromtxt(TRACK, delimiter=',', names=True)
    return c['s_m'], c['x_m'], c['y_m'], c['heading_rad'][0]


def qfilt(u):
    k = np.ones(QW)/QW
    up = np.r_[u[-QW:], u, u[:QW]]   # lap wraps around
    return np.convolve(np.convolve(up, k, 'same')[::-1], k, 'same')[::-1][QW:-QW]


def run(ilc):
    s, px, py, th0 = track()
    lap = s[-1] + np.hypot(px[0] - px[-1], py[0] - py[-1])
    nb = int(round(lap/BIN))
    u = np.zeros(nb)
    x, y, th, vl, vr = 0.0, 0.0, th0, 0.0, 0.0
    i = 0          # nearest track index (searched locally, so it goes the right way through the crossing)
    n = len(px)
    laps = []      # per lap: (s, cte)
    cur_s, cur_e, cur_b = [], [], []
    done = 0
    prev_s = 0.0
    i = 0
    while done < NLAPS:
        # where are we on the track
        idx = (i + np.arange(-5, 40)) % n
        i = idx[np.argmin((px[idx] - x)**2 + (py[idx] - y)**2)]
        tx, ty = np.cos(np.arctan2(py[(i+1) % n] - py[i-1], px[(i+1) % n] - px[i-1])), np.sin(np.arctan2(py[(i+1) % n] - py[i-1], px[(i+1) % n] - px[i-1]))
        e = -(x - px[i])*ty + (y - py[i])*tx   # + = car left of the line
        si = s[i]
        if si < prev_s - 1.0 and len(cur_b) > 30:   # wrapped -> lap done (not the start)
            e_lap = np.full(nb, np.nan)
            b = np.array(cur_b); ee = np.array(cur_e)
            for bb in range(nb):   # mean error per bin
                m = b == bb
                if m.any():
                    e_lap[bb] = ee[m].mean()
            e_lap = np.where(np.isnan(e_lap), np.interp(np.arange(nb), np.nonzero(~np.isnan(e_lap))[0], e_lap[~np.isnan(e_lap)]), e_lap)
            laps.append(e_lap)
            if ilc:
                u = qfilt(u - L_ILC*np.roll(e_lap, -LEAD))
            done += 1
            cur_b, cur_e = [], []
        prev_s = si
        b = min(int(si/BIN), nb - 1)
        cur_b.append(b); cur_e.append(e)
        # pure pursuit
        j = i
        while np.hypot(px[j % n] - x, py[j % n] - y) < LD:
            j += 1
        gx, gy = px[j % n] - x, py[j % n] - y
        a = np.arctan2(gy, gx) - th
        w = 2*V*np.sin(a)/LD + u[b]
        # wheels
        vlc, vrc = V - w*H, V + w*H
        vl += (vlc - vl)/TAU*DT
        vr += (vrc - vr)/TAU*DT
        k = WEAK if done + 1 >= DIST_LAP else 1.0
        v_, w_ = (vl + k*vr)/2, (k*vr - vl)/(2*H)
        x += v_*np.cos(th)*DT; y += v_*np.sin(th)*DT; th += w_*DT
    return np.array(laps), BIN*np.arange(nb)


if __name__ == '__main__':
    fb, sb = run(False)
    il, _ = run(True)
    rms = lambda E: np.sqrt(np.mean(E**2, axis=1))*1000
    print('feedback rms [mm] laps 1-5', rms(fb)[:5].round(1), ' 18-22', rms(fb)[17:22].round(1), ' last', rms(fb)[-1].round(1))
    print('ilc      rms [mm] laps 1-5', rms(il)[:5].round(1), ' 18-22', rms(il)[17:22].round(1), ' last', rms(il)[-1].round(1))
    os.makedirs(OUT, exist_ok=True)
    np.savez(os.path.join(OUT, 'lap_sim.npz'), fb=fb, ilc=il, s=sb, dist_lap=DIST_LAP, v=V, ld=LD)

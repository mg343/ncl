# small nlc rover - beigi's model (setup doc round 1, eq 2-3) + his open loop tests
# goal: get the same numbers as his tables 6-10 so our sim = his sim before touching the car
# input is voltage per side (Vc +- Vd), no controller
# run from repo root: python sim/rover_open_loop.py

import numpy as np
import matplotlib.pyplot as plt
import os

DATA = os.path.join(os.path.dirname(__file__), 'mini-rover_sim_config', 'data')
TESTS = os.path.join(os.path.dirname(__file__), 'mini-rover_sim_config', 'setup', 'tests.csv')

# rover (table 3)
R = 0.0325     # wheel radius [m]
H = 0.119      # half track [m]
LB = 0.10      # wheelbase [m]
M = 1.7        # mass [kg], estimate
IZ = 0.015     # yaw inertia [kg m^2], estimate
JW = 1.0e-4    # wheel + motor inertia at the wheel [kg m^2], estimate

# motors / battery / floor (table 4)
KE = 12/30.0       # back emf at the wheel [V s/rad] = 12 V / no-load speed
KR = 0.5/12        # kt/Ra [N m/V] = stall torque / 12 V
RA = KE/KR         # winding resistance, 9.6 ohm
BV = 0.002         # gear viscous friction per wheel [N m s/rad]
VN = 12.0          # battery [V]
RINT = 0.1         # battery internal resistance [ohm]
CRR = 0.04         # rolling resistance
MU_LAT = 0.5       # lateral friction
VS = 0.01          # friction smoothing speed [m/s]
G = 9.81

DT = 1e-4          # integration step [s], motor time const is ~5 ms so needs small steps
CTRL = 0.01        # command / logging period [s] (100 Hz)


def step(v, w, Vl, Vr, crr=CRR):
    # one integration step of eq 2-3, returns new v, w and battery current
    wl = (v - H*w)/R
    wr = (v + H*w)/R
    # battery drop uses the current of the four motors (2 per side)
    I = 2*(abs(Vl - KE*wl) + abs(Vr - KE*wr))/RA
    k = 1 - RINT*I/VN
    tl = 2*KR*(Vl*k - KE*wl) - 2*BV*wl
    tr = 2*KR*(Vr*k - KE*wr) - 2*BV*wr
    dv = ((tl + tr)/R - crr*M*G*np.tanh(v/VS)) / (M + 4*JW/R**2)
    dw = (H*(tr - tl)/R - MU_LAT*M*G*(LB/2)*np.tanh(w*(LB/2)/VS)) / (IZ + 4*JW*H**2/R**2)
    return v + dv*DT, w + dw*DT, I


def run_const(Vc, Vd, T, T_after=1.0):
    # constant input for T seconds then duty 0 (motors brake), logged at 100 Hz
    x = y = th = v = w = 0.0
    n_in, n_tot = int(round(T/DT)), int(round((T + T_after)/DT))
    every = int(round(CTRL/DT))
    t_log, v_log, w_log, I_log, x_log, th_log = [], [], [], [], [], []
    for n in range(n_tot):
        if n < n_in:
            Vl, Vr = min(Vc - Vd, VN), min(Vc + Vd, VN)
        else:
            Vl, Vr = 0.0, 0.0
        v, w, I = step(v, w, Vl, Vr)
        x += v*np.cos(th)*DT
        y += v*np.sin(th)*DT
        th += w*DT
        if (n+1) % every == 0:
            t_log.append((n+1)*DT); v_log.append(v); w_log.append(w); I_log.append(I)
            x_log.append(np.hypot(x, y)); th_log.append(th)
    return [np.array(a) for a in (t_log, v_log, w_log, I_log, x_log, th_log)]


def measures(t, q, pos, T, I):
    # speed = mean over last 0.2 s of input, t63, distance at end of input, current at end, stop after
    i_end = np.argmin(abs(t - T))
    fin = q[(t > T - 0.2) & (t <= T + 1e-9)].mean()
    t63 = t[np.argmax(q >= 0.63*fin)]
    return fin, t63, pos[i_end], I[i_end], pos[-1] - pos[i_end]


def free_wheel(V, T=0.5):
    # wheels off the floor, each wheel on its own motor
    wf = 0.0
    ts, ws = [], []
    for n in range(int(round(T/DT))):
        I = 4*(V - KE*wf)/RA
        k = 1 - RINT*I/VN
        wf += (KR*(V*k - KE*wf) - BV*wf)/JW*DT
        ts.append((n+1)*DT); ws.append(wf)
    ts, ws = np.array(ts), np.array(ws)
    fin = ws[ts > T - 0.2].mean()
    I = 4*(V*k - KE*wf)/RA   # current at the motors after the battery drop
    return fin, I, ts[np.argmax(ws >= 0.63*fin)]


def replay(alpha):
    # send the lap's model voltages open loop, compare to the reference + centerline
    ref = np.genfromtxt(os.path.join(DATA, 'reference_laps', 'ref_lap_a%03d.csv' % round(alpha*100)), delimiter=',', names=True)
    c = np.genfromtxt(os.path.join(DATA, 'track_centerline.csv'), delimiter=',', names=True)
    x = y = v = w = 0.0
    th = ref['theta_rad'][0]
    every = int(round(CTRL/DT))
    xs, ys = [], []
    for k in range(len(ref)):
        Vl, Vr = ref['V_left_model_V'][k], ref['V_right_model_V'][k]
        # rough strip: 3x rolling resistance
        s_near = c['s_m'][np.argmin((c['x_m'] - x)**2 + (c['y_m'] - y)**2)] if k > 0 else 0
        crr = 3*CRR if 2.318 <= s_near <= 2.594 else CRR
        xs.append(x); ys.append(y)  # position at the sample time
        for j in range(every):
            v, w, I = step(v, w, Vl, Vr, crr)
            x += v*np.cos(th)*DT
            y += v*np.sin(th)*DT
            th += w*DT
    xs, ys = np.array(xs), np.array(ys)
    err = np.hypot(xs - ref['x_m'], ys - ref['y_m'])
    off = np.min(np.hypot(xs[:, None] - c['x_m'][None], ys[:, None] - c['y_m'][None]), axis=1)
    return ref, xs, ys, err, off


def beigi(test, inp):
    # his sim numbers for one test/input, in the same order as his table (not in the repo, from his folder)
    import csv
    return tuple(float(r['simulation']) for r in csv.DictReader(open(TESTS))
                 if r['test'].startswith(test) and r['input'] == inp and r['simulation'])


if __name__ == '__main__':
    outdir = os.path.join(os.path.dirname(__file__), 'out')
    os.makedirs(outdir, exist_ok=True)

    print('table 6 - free wheels          (beigi: speed rad/s, current A, t63 ms)')
    for V in [3, 6, 9, 12]:
        sp, I, t63 = free_wheel(V)
        print(V, 'V  ', round(sp, 3), round(I, 4), round(t63*1000, 2), '   beigi', beigi('Free wheels', '%g V' % V))

    print('\ntable 7 - straight 1.5 s       (speed m/s, t63 s, dist m, current A, stop m)')
    for V in [0.5, 1, 2, 3, 6, 9, 12]:
        t, v, w, I, d, th = run_const(V, 0, 1.5)
        r = measures(t, v, d, 1.5, I)
        print(V, 'V  ', [round(float(q), 4) for q in r], '   beigi', beigi('Straight run', 'Vc %g V' % V))

    print('\ntable 8 - spin in place 1.5 s  (yaw deg/s, t63 s, angle deg, current A, stop deg)')
    for V in [0.5, 1, 2, 3, 6, 9, 12]:
        t, v, w, I, d, th = run_const(0, V, 1.5)
        r = measures(t, np.degrees(w), np.degrees(th), 1.5, I)
        print(V, 'V  ', [round(float(q), 3) for q in r], '   beigi', beigi('Spin in place', 'Vd %g V' % V))

    print('\ntable 9 - circles Vc 6 V, 3 s  (speed m/s, yaw deg/s, radius m)')
    for V in [0.5, 1, 2, 3]:
        t, v, w, I, d, th = run_const(6, V, 3.0, T_after=0.0)
        sp = v[t > 2.8].mean(); yr = w[t > 2.8].mean()
        print(V, 'V  ', round(sp, 4), round(np.degrees(yr), 2), round(sp/yr, 4), '   beigi', beigi('Circle', 'Vd %g V' % V))

    print('\ntable 10 - replay of lap voltages  (dist from ref at 1,2,4,8 s, end, max offset from centerline [mm])')
    for a in [0.5, 0.6, 0.7]:
        ref, xs, ys, err, off = replay(a)
        t = ref['t_s']
        at = [float(err[np.argmin(abs(t - tt))])*1000 for tt in [1, 2, 4, 8]]
        print('alpha', a, '  ', [round(q, 1) for q in at], round(err[-1]*1000, 1), round(off.max()*1000, 1),
              '  out of corridor:', 'yes' if off.max() > 0.15 else 'none', '   beigi', beigi('Replay', 'alpha %.2f' % a))
        if a == 0.5:
            c = np.genfromtxt(os.path.join(DATA, 'track_centerline.csv'), delimiter=',', names=True)
            plt.figure(figsize=(8, 4.5))
            plt.plot(c['left_edge_x_m'], c['left_edge_y_m'], color='0.7', lw=0.8)
            plt.plot(c['right_edge_x_m'], c['right_edge_y_m'], color='0.7', lw=0.8, label='corridor')
            plt.plot(c['x_m'], c['y_m'], 'k--', lw=1, label='centerline')
            plt.plot(xs, ys, lw=1, label='replay (open loop)')
            st = c['rough_strip'] == 1
            plt.plot(c['x_m'][st], c['y_m'][st], color='C3', lw=4, alpha=0.5, label='rough strip')
            plt.axis('equal')
            plt.xlabel('x [m]'); plt.ylabel('y [m]')
            plt.title('replay of lap voltages, alpha 0.5')
            plt.legend(loc='upper right', fontsize=8)
            plt.savefig(os.path.join(outdir, 'replay_a050.png'), dpi=150)
    # plt.show()

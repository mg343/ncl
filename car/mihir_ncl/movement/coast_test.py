# coast down test for rolling resistance (M15 tile, M16 rough strip / mat). CAR ON THE FLOOR, ~1 ft clear in front
# drive straight at DUTY until V_CUT (or MAX_D / T_RUN), cut the motors (L298N coasts), log the encoders until it stops
# short on purpose so it fits in 1 ft: ~8 cm driving + ~12 cm coasting on tile, less on the mat
# (12/09 first try: 45% for 0.5 s only got to 0.23 m/s, on the floor it speeds up way slower than wheels up)
# decel while coasting / g = c_rr (everything that slows it: tires + gears). run it on tile and on the mat -> ratio
# direct duty through pigpiod, no ros (robot_launch.py cant be running). no sudo
# how to run (on the pi):
#   python3 ~/mihir_ncl/movement/coast_test.py tile     # car on plain tile
#   python3 ~/mihir_ncl/movement/coast_test.py mat      # whole car on the mat, back wheels at the back edge, ~1 ft of mat ahead
# do each 2-3 times. results get added to logs/coast_tests_v2.csv, prints the mean c_rr per surface + mat/tile
# ctrl+c / ssh drop -> motors off

import sys, os, time, signal
import numpy as np
import pigpio

LEFT = (16, 20, 12)    # fwd, rev, en (pwm)
RIGHT = (6, 5, 13)
ENC = [('lf', 17, 4), ('lb', 22, 27), ('rf', 23, 24), ('rb', 25, 8)]
CPR = 1920        # edges per wheel turn
R = 0.0325        # wheel radius [m]
F_PWM = 1700      # [Hz]
DUTY = 0.70       # same on both surfaces so they compare
V_CUT = 0.35      # [m/s] cut once its going this fast
T_RUN = 1.0       # [s] max driving before the cut
MAX_D = 0.15      # [m] cut early once its gone this far no matter what (1 ft of room)
T_COAST = 2.5     # [s] max coast logging
DT = 0.01
G = 9.81
SURF = sys.argv[1] if len(sys.argv) > 1 else 'tile'
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'logs', 'coast_tests_v2.csv')   # v2 = 70% / cut at 0.35 m/s (v1 was 45%, didnt get up to speed)

pi = None
n = {k: 0 for k, a, b in ENC}


def stop(*a):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGHUP, stop)


def drive(d):
    for f, r, e in (LEFT, RIGHT):
        pi.write(r, 0)
        pi.write(f, 1 if d > 0 else 0)
        pi.hardware_PWM(e, F_PWM if d > 0 else 0, int(d*1e6))


def log_for(T, dmax=1e9, vcut=1e9):
    rows = []
    t0 = time.time()
    c0 = np.mean([n[k] for k, a, b in ENC])
    while time.time() - t0 < T:
        rows.append([time.time()] + [n[k] for k, a, b in ENC])
        d = (np.mean(rows[-1][1:]) - c0) / CPR * 2*np.pi*R
        if d > dmax:
            break
        if len(rows) > 3:   # speed over the last 30 ms
            v = (np.mean(rows[-1][1:]) - np.mean(rows[-4][1:])) / CPR * 2*np.pi*R / (rows[-1][0] - rows[-4][0])
            if v > vcut:
                break
        time.sleep(DT)
    return np.array(rows)


try:
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit('cant connect to pigpiod')
    for f, r, e in (LEFT, RIGHT):
        for p in (f, r, e):
            pi.set_mode(p, pigpio.OUTPUT)
    drive(0)
    for k, a, b in ENC:
        for p in (a, b):
            pi.set_mode(p, pigpio.INPUT)
            pi.callback(p, pigpio.EITHER_EDGE, lambda g, l, t, k=k: n.__setitem__(k, n[k]+1))

    if input('surface "%s", car on the floor, ~1 ft clear ahead? type y: ' % SURF).strip() != 'y':
        sys.exit('skipped')
    drive(DUTY)
    run = log_for(T_RUN, MAX_D, V_CUT)
    drive(0)                       # coast
    co = log_for(T_COAST)
    drive(0)

    # car speed = mean of the 4 wheels, 30 ms windows
    t = co[:, 0] - co[0, 0]
    dist = (co[:, 1:].mean(1) - co[0, 1:].mean()) / CPR * 2*np.pi*R
    k3 = 3
    tm = (t[k3:] + t[:-k3]) / 2
    v = (dist[k3:] - dist[:-k3]) / (t[k3:] - t[:-k3])
    v0 = v[:5].mean()
    # fit a straight line to v(t) between 90% of v0 and 0.05 m/s (dry friction -> linear slowdown)
    m = (v < 0.9*v0) & (v > 0.05) & (tm < tm[np.argmax(v < 0.05)] if (v < 0.05).any() else True)
    a = -np.polyfit(tm[m], v[m], 1)[0]
    stopped = tm[np.argmax(v < 0.02)] if (v < 0.02).any() else np.nan
    d_run = (run[-1, 1:].mean() - run[0, 1:].mean()) / CPR * 2*np.pi*R
    crr = a / G
    print('drove %.2f m, cut at %.2f m/s, coasted %.3f m in %.2f s' % (d_run, v0, dist[-1], stopped))
    print('decel %.3f m/s^2 -> c_rr = %.3f   (%s)' % (a, crr, SURF))
    print('(fit on %d points)' % m.sum())

    new = not os.path.exists(OUT)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, 'a') as f:
        if new:
            f.write('time,surface,duty,v0,coast_dist,decel,crr\n')
        f.write('%s,%s,%.2f,%.3f,%.4f,%.4f,%.4f\n' % (time.strftime('%m%d_%H%M%S'), SURF, DUTY, v0, dist[-1], a, crr))
    np.savetxt(os.path.join(HERE, 'logs', time.strftime('coast_%m%d_%H%M%S_') + SURF + '.csv'),
               np.r_[run, co], delimiter=',', header='t,lf,lb,rf,rb', comments='', fmt='%.4f')

    # all runs so far
    d = np.genfromtxt(OUT, delimiter=',', names=True, dtype=None, encoding=None)
    d = np.atleast_1d(d)
    mean = {}
    for s in np.unique(d['surface']):
        c = d['crr'][d['surface'] == s]
        mean[s] = c.mean()
        print('  %-6s %d runs: c_rr %.3f +- %.3f' % (s, len(c), c.mean(), c.std()))
    if 'tile' in mean and SURF != 'tile' and SURF in mean:
        print('  %s / tile = %.2f x' % (SURF, mean[SURF] / mean['tile']))
except KeyboardInterrupt:
    print('\nstopped early')
finally:
    if pi is not None and pi.connected:
        drive(0)
        pi.stop()
        print('motors off')

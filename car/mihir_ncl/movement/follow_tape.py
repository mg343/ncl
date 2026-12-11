# step 5: follow the taped 8 w/ the camera until ctrl+c
# w/ the map (track_map.csv, the tape plan dots, not in the repo):
#   the car keeps the 8 as a map on top of odom. camera -> tape -> only tape that lines up w/ the map (GATE) counts
#   (other tape, the other track next to the 8, chairs dont) -> nudge the map onto the tape it sees (odom drifts)
#   -> pure pursuit on the map, LOOKAHEAD ahead. so gaps in the tape, the crossing (map goes straight through)
#   and the tips where the camera sees nothing are covered by the map. stops if it drives LOST_D w/o seeing the 8
#   start: car on the X center pointing down one arm. which way that loop turns comes from the first frames
# w/o the map file (or no odom): old way, remembered tape + cubic fit + pure pursuit on that
# stream on :8080 shows what its doing (red = path, yellow = target)
# needs: ros2 launch rover_hardware robot_launch.py
# starts 3 s after it first sees the tape
# loses the tape -> stops and waits (starts again if it sees it again). ctrl+c = stop
# logs every frame to logs/run_<time>.csv (odom pose, cmds, cte, wheel pid) -> plot_run.py splits it into laps

import threading, time, os
import numpy as np
import tape

V = 0.5            # [m/s] inner wheel has to stay over ~0.4 m/s or the car's wheel pid pulses it (38% min duty). 0.55+ loses the tape in the offline test
LOOKAHEAD = 0.35   # [m] from the car center. tip of the 8 is ~0.64 m radius, bigger lookahead cuts the corner more
WMAX = 4.0         # [rad/s] (what gets sent, after / YAW_K)
YAW_K = 0.89       # skid steer: the car really turns this much of what the wheels say (calib_turn.py 12/11: 361 odom, ~320 real)
                   # -> odom turns get scaled by it, and w sent = w wanted / YAW_K
LOST = 0.5         # [s] no path this long -> stop
KEEP_BEHIND = 0.15 # [m] keep remembered tape until its this far behind the car center
WSTEP = 0.15       # [rad/s] max change of w per frame, so it doesnt jerk between targets
MAP_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'track_map.csv')
GATE = 0.07        # [m] seen tape has to be this close to the map. the other track is ~15 cm off the 8
GATE_GROW = 0.15   # [m per m driven blind] gate grows while it cant see the 8 (end of the arms, the camera cant see into the loop)
GATE_MAX = 0.12    # [m] but never past this (other track)
FIX = 0.5          # fraction of the map vs seen tape offset fixed each frame
FIX_MAX = (0.03, np.radians(3))   # [m, rad] max fix per frame
ROT_SPAN = 0.2     # [m] only turn the map if the tape it sees is at least this long
LOST_D = 1e9       # [m] driven w/o seeing the 8 -> stop. off for now, mihir stops it (stop.sh) if it goes off
DS = 0.01          # [m] map spacing
SMOOTH = 0.05      # [m] how much the map corners get rounded (tightest radius 0.26 m, map w/in ~1 cm of the tape)
H = 0.12           # [m] half the track (wheel to center)
V_OUT = 0.6        # [m/s] outer wheel tops out ~0.62 -> slow down in the tips so it can still make the turn
LA_MIN = 0.18      # [m] lookahead in the tightest part of the tips (LOOKAHEAD on straights)
LA_K = 0.25        # lookahead = LOOKAHEAD / (1 + LA_K * curvature)
DELAY = 0.1        # [s] camera + wheel lag, aim from where the car will be by then
VIEW_X = 0.32      # [m] camera sees the floor from ~0.29 m ahead of the car center (23 deg tilt)
VIEW_A = np.radians(30)   # and about this far to each side (69 deg fov)


def load_map():
    # lap of the 8 resampled every DS, turned so the first arm points along +x (= the car at the start)
    if not os.path.exists(MAP_FILE):
        return None
    P = np.genfromtxt(MAP_FILE, delimiter=',', skip_header=3)
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    ss = np.arange(0, s[-1], DS)
    P = np.c_[np.interp(ss, s, P[:, 0]), np.interp(ss, s, P[:, 1])]
    # the dots are the corners of straight tape pieces, the real 8 is smooth (pieces are w/in 1/2 in of it)
    # -> round the corners off (closed lap, gaussian over SMOOTH m). corners are too sharp for the car to follow
    n = int(3*SMOOTH/DS)
    g = np.exp(-0.5*(np.arange(-n, n + 1)*DS/SMOOTH)**2)
    g /= g.sum()
    P = np.c_[[np.convolve(np.r_[P[-n:, j], P[:, j], P[:n, j]], g, 'valid') for j in (0, 1)]].T
    a = np.arctan2(P[30, 1], P[30, 0])
    c, sn = np.cos(-a), np.sin(-a)
    return np.c_[c*P[:, 0] - sn*P[:, 1], sn*P[:, 0] + c*P[:, 1]]


MAP = load_map()


def curvature(P, n=8):
    # |1/radius| along the map, heading change over +-n points (smooths the kinks between tape pieces)
    hd = np.unwrap(np.arctan2(*np.diff(np.vstack([P, P[:1]]), axis=0)[:, ::-1].T))
    k = np.abs(np.roll(hd, -n) - np.roll(hd, n))/(2*n*DS)
    k[np.abs(np.roll(hd, -n) - np.roll(hd, n)) > np.pi] = 0   # wrap at the lap end
    return k


MAP_K = curvature(MAP) if MAP is not None else None


def to_car(P, pose):
    x, y, th = pose
    c, s = np.cos(th), np.sin(th)
    d = P - [x, y]
    return np.c_[c*d[:, 0] + s*d[:, 1], -s*d[:, 0] + c*d[:, 1]]


def to_world(P, pose):
    x, y, th = pose
    c, s = np.cos(th), np.sin(th)
    return np.c_[x + c*P[:, 0] - s*P[:, 1], y + s*P[:, 0] + c*P[:, 1]]


def cte(path):
    # cross track error [m] = how far the car center is from the tape, + = car is left of the tape
    # path is in the car frame, remembered tape behind the car means it covers x = 0
    if len(path) < 2:
        return np.nan
    i = np.argmin(np.hypot(path[:, 0], path[:, 1]))
    if abs(path[i, 0]) > 0.03:   # path doesnt reach the car yet (start, or no odom) -> dont know
        return np.nan
    return -np.sign(path[i, 1])*np.hypot(*path[i])


LOG_COLS = 't,x,y,th,v,w,going,cte,lc,lm,rc,rm'


def log_line(t, pose, v, w, going, e, pid=None):
    pid = pid if pid is not None else [np.nan]*4
    return '%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%d,%.4f,%.3f,%.3f,%.3f,%.3f\n' % ((t,) + tuple(pose) + (v, w, going, e) + tuple(pid[:4]))


def follow(img, cam, pose, st):
    # one frame. st keeps the memory between frames. returns v, w, mask, path (car frame), target
    g = None
    if 'g' in st:   # where the tape started last frame, moved into this frame
        gp = to_car(st['g'][None, :2], pose)[0]
        gd = to_car(np.array([st['g'][2:] + st['g'][:2]]), pose)[0] - gp
        g = np.r_[gp, gd/np.linalg.norm(gd)]
    m, pts = tape.process(img, cam, g)
    old = to_car(st['mem'], pose) if len(st.get('mem', [])) else np.zeros((0, 2))
    if len(pts):
        old = old[(old[:, 0] > -KEEP_BEHIND) & (old[:, 0] < pts[0, 0])]   # remembered bit between the car and what it sees now
        d0 = pts[min(2, len(pts) - 1)] - pts[0] if len(pts) > 1 else np.array([1.0, 0.0])
        w0 = to_world(np.array([pts[0], pts[0] + d0]), pose)
        st['g'] = np.r_[w0[0], w0[1] - w0[0]]
    else:
        old = old[old[:, 0] > -KEEP_BEHIND]
    path = np.vstack([old, pts]) if len(pts) else old
    st['mem'] = to_world(path, pose) if len(path) else np.zeros((0, 2))
    path = tape.smooth_path(path, 60)
    target = None
    if len(path) > 3:
        d = np.hypot(path[:, 0], path[:, 1])
        ahead = np.nonzero((d >= LOOKAHEAD) & (path[:, 0] > 0))[0]
        if len(ahead):
            target = path[ahead[0]]
        elif d[-1] > 0.15 and path[-1, 0] > 0:
            target = path[-1]
    if target is None:
        return 0.0, 0.0, m, path, None
    a = np.arctan2(target[1], target[0])
    w = np.clip(2*V*np.sin(a)/np.hypot(*target), -WMAX, WMAX)
    return V, w, m, path, target


def near_idx(M, p, i0, back, ahead):
    # closest map point to p, only looking from i0-back to i0+ahead (wraps around the lap). so it stays on its branch at the crossing
    idx = np.arange(i0 - back, i0 + ahead) % len(M)
    return idx[np.argmin(np.hypot(*(M[idx] - p).T))]


def line_up(P, M, n=8, lim=(0.08, np.radians(10))):
    # move P (tape seen, car frame) onto M (part of the map, car frame): nearest points + 2d rigid fit, n times
    # returns median miss, R, t (R P + t ~ M). more than lim (m, rad) off = no fit (start: car ~on the X center)
    Rm, t = np.eye(2), np.zeros(2)
    for k in range(n):
        Q = P @ Rm.T + t
        near = M[np.argmin(np.hypot(*(Q[:, None, :] - M[None]).transpose(2, 0, 1)), 1)]
        ca, cb = P.mean(0), near.mean(0)
        Hm = (P - ca).T @ (near - cb)
        a = np.arctan2(Hm[0, 1] - Hm[1, 0], Hm[0, 0] + Hm[1, 1])
        Rm = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        t = cb - Rm @ ca
    Q = P @ Rm.T + t
    e = np.median(np.hypot(*(Q[:, None, :] - M[None]).transpose(2, 0, 1)).min(1))
    if np.hypot(*t) > lim[0] or abs(a) > lim[1]:
        e = np.inf
    return e, Rm, t


def follow_map(img, cam, pose, st):
    # one frame w/ the map. st['map'] = the 8 in the odom frame once its placed, st['i'] = where the car is on it
    x, y, th = pose
    car = np.array([x, y])
    if 'map' not in st:
        # first frames: car on the X center pointing down an arm. the loop turns one way or the other, try both
        # also finds the camera tilt (mount is cardboard) and how far the car is off the X center:
        # for each tilt, line the tape it sees up w/ the start of the map, keep the tilt that fits best
        m, pts = tape.process(img, cam)
        if (m > 0).sum() < 300:
            return 0.0, 0.0, m, pts, None
        best = (np.inf, None, None, None)
        p0 = tape.CAM_PITCH
        for pitch in p0 + np.radians(np.arange(-4, 4.1, 1.0)):   # around whats set in tape.py
            tape.CAM_PITCH = pitch
            _, pp = tape.process(img, cam)
            if len(pp) < 8:
                continue
            for M in (MAP, MAP*[1, -1]):
                e, Rm, t = line_up(pp, M[:150])
                if e < best[0]:
                    best = (e, pitch, M, (Rm, t))
        if best[1] is None:
            tape.CAM_PITCH = p0
            return 0.0, 0.0, m, pts, None
        e, tape.CAM_PITCH, M, (Rm, t) = best
        st['map'] = to_world((M - t) @ Rm, pose)   # map in the car frame = undo the line up
        st['i'], st['lost'], st['last'] = 0, 0.0, car
        print('map placed, loop turns %s, camera tilt %.1f deg, car %.0f mm / %.1f deg off the X center (fit %.1f mm)' % (
            'left' if M[100, 1] > 0 else 'right', np.degrees(tape.CAM_PITCH), 1000*np.hypot(*t), np.degrees(np.arctan2(Rm[1, 0], Rm[0, 0])), 1000*e))
    M = st['map']
    st['i'] = near_idx(M, car, st['i'], 10, 60)
    # walk the tape starting where the map says it is: first map point ahead thats inside the camera view
    # (in the tips the map 0.35 m ahead is off to the side, out of view). also a plain walk (closest tape ahead),
    # both get checked against the map, keep the one that found more of the 8
    ahead = to_car(M[(st['i'] + np.arange(0, 150)) % len(M)], pose)
    vis = np.nonzero((ahead[:, 0] > VIEW_X) & (np.abs(np.arctan2(ahead[:, 1], ahead[:, 0])) < VIEW_A))[0]
    cands = []
    if len(vis):
        j = vis[0]
        d = ahead[min(j + 5, len(ahead) - 1)] - ahead[j]
        m, pts = tape.process(img, cam, np.r_[ahead[j], d/(np.linalg.norm(d) + 1e-9)])
        cands.append(pts)
    else:
        m = tape.tape_mask(img, cam)
    cands.append(tape.walk(tape.top_down(m, cam)))
    if st['lost'] > 0.05:
        # been blind (tips: the camera cant see into the loop, odom slips in the turn) -> line the map up w/ the tape
        # in view in one go. only against the map around here, max GATE_MAX / 15 deg off, so it cant jump to other tape
        loc = to_car(M[(st['i'] + np.arange(-20, 150)) % len(M)], pose)
        best = (0.015, None)
        for pts in cands:
            if len(pts) >= 12:   # needs a good long piece of tape, else it can line up w/ the wrong thing
                e, Rm, t = line_up(pts, loc, lim=(GATE_MAX, np.radians(15)))
                if e < best[0]:
                    best = (e, (Rm, t))
        if best[1] is not None:
            Rm, t = best[1]
            st['map'] = M = to_world((to_car(M, pose) - t) @ Rm, pose)
            st['i'] = near_idx(M, car, st['i'], 30, 60)
            print('found the 8 again after %.2f m blind, map moved %.0f mm / %.1f deg' % (st['lost'], 1000*np.hypot(*t), np.degrees(np.arctan2(Rm[1, 0], Rm[0, 0]))))
    gate = min(GATE + GATE_GROW*st['lost'], GATE_MAX)   # still look a bit wider while blind
    good = []
    for pts in cands:
        g = []
        for p in to_world(pts, pose) if len(pts) else []:
            k = near_idx(M, p, st['i'], 10, 150)
            if np.hypot(*(M[k] - p)) > gate:
                break
            g.append((p, M[k]))
        if len(g) > len(good):
            good = g
    if len(good) >= 4:
        # nudge the map onto the tape (2d rigid fit, rotation about the car)
        A = np.array([q for p, q in good]) - car
        B = np.array([p for p, q in good]) - car
        ca, cb = A.mean(0), B.mean(0)
        Hm = (A - ca).T @ (B - cb)
        da = np.arctan2(Hm[0, 1] - Hm[1, 0], Hm[0, 0] + Hm[1, 1])
        da = np.clip(FIX*da, -FIX_MAX[1], FIX_MAX[1])
        if np.ptp(B, axis=0).max() < ROT_SPAN:   # short bit of tape -> angle is just noise, only shift
            da = 0.0
        c, sn = np.cos(da), np.sin(da)
        Rm = np.array([[c, -sn], [sn, c]])
        t = cb - Rm @ ca
        t *= FIX
        t *= min(1, FIX_MAX[0]/(np.linalg.norm(t) + 1e-9))
        st['map'] = M = (M - car) @ Rm.T + car + t
        st['lost'] = 0.0
    else:
        st['lost'] += np.linalg.norm(car - st['last'])
    st['last'] = car
    seen = np.array([p for p, q in good]) if good else np.zeros((0, 2))
    # pure pursuit on the map. curve just ahead (from the map) -> slower + look closer, so it turns in early + tight
    kap = MAP_K[(st['i'] + np.arange(0, 30)) % len(M)].max()
    v = min(V, V_OUT/(1 + kap*H))
    la = np.clip(LOOKAHEAD/(1 + LA_K*kap), LA_MIN, LOOKAHEAD)
    w0 = st.get('w', 0.0)
    pp = (x + v*DELAY*np.cos(th + w0*DELAY/2), y + v*DELAY*np.sin(th + w0*DELAY/2), th + w0*DELAY)   # where the car will be
    ahead = M[(st['i'] + np.arange(0, 120)) % len(M)]
    path = to_car(ahead, pp)
    d = np.hypot(path[:, 0], path[:, 1])
    k = np.nonzero((d >= la) & (np.arange(len(d)) > np.argmin(d)))[0]
    if st['lost'] > LOST_D or not len(k):
        if st['lost'] > LOST_D and not st.get('said_lost'):
            print('lost the 8 (%.2f m w/o seeing it), stopping' % st['lost'])
            st['said_lost'] = True
        return 0.0, 0.0, m, path, None
    target = path[k[0]]
    a = np.arctan2(target[1], target[0])
    w = np.clip(2*v*np.sin(a)/np.hypot(*target), -WMAX, WMAX)
    st['seen'] = to_car(seen, pose) if len(seen) else seen
    path, target = to_car(ahead, pose), to_car(to_world(target[None], pp), pose)[0]   # for the stream, from where it is now
    return v, w, m, path, target


def map_cte(st, pose):
    # cross track error to the (fixed up) map, + = car left of it
    if 'map' not in st:
        return np.nan
    M = st['map']
    i = st['i']
    a, b = M[i], M[(i + 1) % len(M)]
    d = b - a
    return (d[0]*(pose[1] - a[1]) - d[1]*(pose[0] - a[0]))/(np.linalg.norm(d) + 1e-9)


def own_pose(odo, st):
    # odom w/ the turns scaled by YAW_K (wheel odom says the car turned more than it did)
    if 'own' not in st:
        st['own'], st['odo'] = np.array(odo, float), np.array(odo, float)
        return tuple(st['own'])
    o, n = st['odo'], np.array(odo, float)
    c, s_ = np.cos(o[2]), np.sin(o[2])
    dx, dy = n[0] - o[0], n[1] - o[1]
    fwd, side = c*dx + s_*dy, -s_*dx + c*dy          # move in the car frame
    dth = (n[2] - o[2] + np.pi) % (2*np.pi) - np.pi
    me = st['own']
    hm = me[2] + YAW_K*dth/2
    me[0] += np.cos(hm)*fwd - np.sin(hm)*side
    me[1] += np.sin(hm)*fwd + np.cos(hm)*side
    me[2] += YAW_K*dth
    st['odo'] = n
    return tuple(me)


def step(img, cam, pose, st):
    # map if we have it + odom, else the old way. smooths w
    if pose is None and 'map' in st:   # odom a bit late this frame -> keep the last one, dont switch ways
        pose = st.get('pose_raw')
    st['pose_raw'] = pose
    if pose is not None and MAP is not None:
        pose = own_pose(pose, st)
    if MAP is not None and pose is not None:
        v, w, m, path, target = follow_map(img, cam, pose, st)
    else:
        v, w, m, path, target = follow(img, cam, pose if pose is not None else (0.0, 0.0, 0.0), st)
    w0 = st.get('w', 0.0)
    w = w0 + np.clip(w - w0, -WSTEP, WSTEP)
    st['w'] = w
    if MAP is not None:
        w = np.clip(w/YAW_K, -WMAX, WMAX)   # ask for more so it really turns w
    return v, w, m, path, target


def run():
    import carlink
    S = carlink.S
    node, pub = carlink.start()
    st = {'mem': np.zeros((0, 2))}
    ctl = {'go_at': None, 't_seen': 0}
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs')
    os.makedirs(d, exist_ok=True)
    fn = os.path.join(d, time.strftime('run_%m%d_%H%M%S.csv'))
    log = open(fn, 'w')
    log.write(LOG_COLS + '\n')
    print('logging to', fn)
    print('map:', MAP_FILE if MAP is not None else 'none, following the tape only')

    def loop():
        t_last = 0
        while not S.get('quit'):
            if S['img'] is None or S['t_img'] == t_last:
                time.sleep(0.005)
                continue
            t_last = S['t_img']
            if time.time() - t_last > 0.3:   # camera stalled
                carlink.send(pub, 0, 0)
                continue
            img = S['img']
            cam = tape.intrinsics(img.shape[1], img.shape[0], S['K'], S['kw'])
            pose = carlink.pose()
            if pose is None:
                st['mem'] = np.zeros((0, 2))   # no odom -> no memory, only what it sees
            v, w, m, path, target = step(img, cam, pose, st)
            now = time.time()
            if target is not None:
                ctl['t_seen'] = now
                if ctl['go_at'] is None:
                    ctl['go_at'] = now + 3.0
                    print('see the tape, going in 3 s')
            going = ctl['go_at'] is not None and now > ctl['go_at'] and now - ctl['t_seen'] < LOST
            if not going:
                v = w = 0.0
                st['w'] = 0.0
            carlink.send(pub, v, w)
            e = map_cte(st, pose) if 'map' in st and pose is not None else cte(path)
            if pose is not None and not log.closed:
                log.write(log_line(now, pose, v, w, going, e, S['pid']))
            txt = ('GO' if going else 'stopped') + '  v %.2f w %.2f  ' % (v, w) + carlink.wheels()
            S['jpg'] = carlink.jpg(tape.draw(img, m, path, cam, target, txt))
            S['jpg2'] = carlink.jpg(m)

    threading.Thread(target=loop, daemon=True).start()
    try:
        carlink.serve()
    except (KeyboardInterrupt, SystemExit):
        print('\nctrl+c')
    carlink.stop(node, pub)
    log.close()
    print('log in', fn, ' ->  python3 plot_run.py', fn)


if __name__ == '__main__':
    run()

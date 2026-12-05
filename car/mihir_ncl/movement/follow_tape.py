# step 5: follow the taped loop w/ the camera until ctrl+c
# camera -> tape mask -> walk along the tape on the floor -> remember it (odom) once it goes under the car
# -> smooth it (cubic, the tape is pieces) -> pure pursuit to the point LOOKAHEAD ahead
# stream on :8080 shows what its doing (red = path, yellow = target)
# needs: ros2 launch rover_hardware robot_launch.py
# put the car on the tape pointing along it. starts 3 s after it first sees the tape
# loses the tape -> stops and waits (starts again if it sees it again). ctrl+c = stop
# logs every frame to logs/run_<time>.csv (odom pose, cmds, cte, wheel pid) -> plot_run.py splits it into laps

import threading, time, os
import numpy as np
import tape

V = 0.5            # [m/s] inner wheel has to stay over ~0.4 m/s or the car's wheel pid pulses it (38% min duty). 0.55+ loses the tape in the offline test
LOOKAHEAD = 0.35   # [m] from the car center. tip of the 8 is ~0.64 m radius, bigger lookahead cuts the corner more
WMAX = 2.0         # [rad/s]
LOST = 0.5         # [s] no path this long -> stop
KEEP_BEHIND = 0.15 # [m] keep remembered tape until its this far behind the car center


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
            v, w, m, path, target = follow(img, cam, pose if pose is not None else (0.0, 0.0, 0.0), st)
            now = time.time()
            if target is not None:
                ctl['t_seen'] = now
                if ctl['go_at'] is None:
                    ctl['go_at'] = now + 3.0
                    print('see the tape, going in 3 s')
            going = ctl['go_at'] is not None and now > ctl['go_at'] and now - ctl['t_seen'] < LOST
            if not going:
                v = w = 0.0
            carlink.send(pub, v, w)
            e = cte(path)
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

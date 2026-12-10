# overhead camera tracker: phone video from above -> car path (x, y, heading) in meters -> error vs the figure 8, per lap
# aruco marker CAR_ID on the car roof (top edge of the marker pointing forward, center over the middle of the 4 wheels)
# 4 aruco markers on the floor at known spots (FLOOR, tape measured from the center of the X) -> homography pixels -> meters
# floor markers also tell if the camera moved during the run
# how to run:  python3 tracking/track_video.py run.mov      -> run_track.csv + run_track.png next to the video

import sys, os
import numpy as np, cv2
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt

IN = 0.0254
CAR_ID = 0
FLOOR = {1: (-50, 28), 2: (50, 28), 3: (50, -28), 4: (-50, -28)}   # floor marker centers [in] from the center of the X, x = long axis
CAM_H = 2.7      # [m] camera height above the floor, MEASURE
MARK_H = 0.12    # [m] car marker height above the floor, MEASURE
TRACK = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'mini-rover_sim_config', 'data', 'track_centerline.csv')

det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
det.getDetectorParameters().cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX


def to_floor(H, p):
    q = cv2.perspectiveTransform(np.asarray(p, float).reshape(-1, 1, 2), H)
    return q.reshape(-1, 2)


def track(video):
    cap = cv2.VideoCapture(video)
    H = None
    ref = None      # floor marker pixels in the first frame, to check the camera didnt move
    drift = 0
    out = []        # t, x, y, th
    while True:
        ok, img = cap.read()
        if not ok:
            break
        t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000   # phones record variable frame rate, so use the timestamps
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = det.detectMarkers(g)
        if ids is None:
            continue
        m = {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}
        fl = [k for k in FLOOR if k in m]
        if H is None and len(fl) == 4:
            px = np.array([m[k].mean(0) for k in FLOOR])
            H, _ = cv2.findHomography(px, np.array([FLOOR[k] for k in FLOOR]) * IN)
            ref = {k: m[k].mean(0) for k in FLOOR}
            # camera straight down -> the point under the camera is about the image center
            nadir = to_floor(H, [[g.shape[1]/2, g.shape[0]/2]])[0]
        if H is None or CAR_ID not in m:
            continue
        for k in fl:
            drift = max(drift, np.linalg.norm(m[k].mean(0) - ref[k]))
        c = to_floor(H, m[CAR_ID])
        # marker is MARK_H up, so it shows up pushed away from the point under the camera. scale it back in
        c = nadir + (c - nadir) * (CAM_H - MARK_H) / CAM_H
        p = c.mean(0)
        f = (c[0] + c[1]) / 2 - p     # center -> middle of the top edge = forward
        out.append([t, p[0], p[1], np.arctan2(f[1], f[0])])
    if H is None:
        sys.exit('never saw all 4 floor markers')
    return np.array(out), drift


def score(run):
    d = np.genfromtxt(TRACK, delimiter=',', names=True)
    P = np.c_[d['x_m'], d['y_m']]
    s, hd = d['s_m'], d['heading_rad']
    # nearest point on the path. only search near the last one, otherwise it jumps branches at the crossing
    n, W = len(P), 40   # 40 pts = 0.4 m each way
    i = [np.argmin(np.sum((P - run[0, 1:3])**2, 1))]
    for p in run[1:, 1:3]:
        w = (i[-1] + np.arange(-W, W + 1)) % n
        i.append(w[np.argmin(np.sum((P[w] - p)**2, 1))])
    i = np.array(i)
    # signed cross track error, + = left of the path
    e = -np.sin(hd[i]) * (run[:, 1] - P[i, 0]) + np.cos(hd[i]) * (run[:, 2] - P[i, 1])
    # new lap when s jumps from the end back to the start
    lap = np.r_[0, np.cumsum(np.diff(s[i]) < -0.5 * s[-1])]
    return P, s[i], e, lap


if __name__ == '__main__':
    video = sys.argv[1]
    run, drift = track(video)
    P, si, e, lap = score(run)
    LAP = np.genfromtxt(TRACK, delimiter=',', names=True)['s_m'][-1]
    base = os.path.splitext(video)[0]
    np.savetxt(base + '_track.csv', np.c_[run, si, e, lap], delimiter=',', header='t,x,y,th,s,cte,lap', comments='', fmt='%.4f')
    print('%d frames tracked, %.1f s, %.0f fps' % (len(run), run[-1, 0] - run[0, 0], (len(run) - 1) / (run[-1, 0] - run[0, 0])))
    print('floor markers moved at most %.1f px (camera moved if this is more than ~2)' % drift)
    print('lap  time [s]  rms cte [mm]  max [mm]')
    for k in np.unique(lap):
        q = lap == k
        full = si[q][0] < 0.2 and si[q][-1] > LAP - 0.2   # only count laps seen start to end
        print('%3d   %6.2f      %6.1f     %6.1f  %s' % (k, run[q, 0][-1] - run[q, 0][0], 1000*np.sqrt(np.mean(e[q]**2)),
              1000*np.abs(e[q]).max(), '' if full else '(partial)'))

    plt.figure(figsize=(12, 4.5))
    plt.subplot(1, 2, 1)
    plt.plot(P[:, 0], P[:, 1], 'k', lw=1, label='figure 8')
    plt.plot(run[:, 1], run[:, 2], 'r', lw=0.8, label='car (overhead cam)')
    plt.axis('equal'); plt.legend(fontsize=8); plt.xlabel('x [m]'); plt.ylabel('y [m]')
    plt.subplot(1, 2, 2)
    for k in np.unique(lap):
        q = lap == k
        plt.plot(si[q], 1000*e[q], lw=0.8, label='lap %d' % k)
    plt.xlabel('s along the lap [m]'); plt.ylabel('cross track error [mm]'); plt.legend(fontsize=7); plt.grid(alpha=.3)
    plt.tight_layout(); plt.savefig(base + '_track.png', dpi=110)
    print('saved ' + base + '_track.csv / .png')

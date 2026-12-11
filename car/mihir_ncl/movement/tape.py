# black electrical tape detection for the car camera + projecting it onto the floor
# used by tape_stream.py, drive_stream.py, follow_tape.py
# tuning on the laptop:  python3 tape.py some_frame.jpg   -> writes some_frame_overlay.jpg + _mask.jpg
#
# floor frame = car frame: X forward from the car center, Y to the left [m]

import numpy as np
import cv2

# detection (tune w/ the /mask view of tape_stream.py)
DARK = 80          # gray below this can be tape (floor is white/gray tiles, tape is ~black)
CONTRAST = 35      # and it has to be this much darker than the floor around it (handles shadows / lighting)
MIN_AREA = 120     # px, smaller blobs = specks / dirt
TAPE_W = 0.019     # [m] electrical tape (3/4 in)
THICK = 2.5        # blobs thicker than this x the tape (at that distance) arent tape (shadows, chair legs, bags)

# camera. CAM_X from the old urdf. 12/10: tilted down on cardboard, level only saw the floor from 0.6 m out
# tilt + height from a frame at the X center: tape width shrinks to 0 at the horizon -> 23 deg w/ the factory fx,
# and 3/4 in tape comes out 19.5 mm wide at 23 deg. lens ~8 in up
CAM_X = 0.074      # [m] forward of the car center
CAM_H = 0.20       # [m] lens height above the floor
CAM_PITCH = np.radians(23)   # [rad] down tilt. sees the floor from ~0.29 m ahead of the car center
HFOV = np.radians(69)   # OAK-D Lite color, only used if /color/camera_info never shows up

# top down grid the mask gets warped onto
GX0, GX1, GY = 0.10, 1.40, 0.70   # X from GX0 to GX1, Y from -GY to GY [m]
RES = 0.005                        # [m] per cell

# walking along the tape
STEP = 0.03        # [m]
REACH = 0.045      # [m] look for tape this close to the next guess
CONE = np.radians(40)   # and within this angle of the current direction (so it goes straight through the crossing)
MAXLEN = 1.2       # [m] stop walking after this much tape


def tape_half_px(h, cam):
    # how many px half the tape should be at each image row (it shrinks w/ distance). 0 above the horizon
    fx, fy, cx, cy = cam
    b = np.arctan((np.arange(h) + 0.5 - cy)/fy)       # angle below the optical axis
    down = CAM_PITCH + b                               # angle below horizontal
    zc = np.where(down > 0.01, CAM_H/np.sin(np.maximum(down, 0.01))*np.cos(b), np.inf)
    return fx*TAPE_W/2/zc


def near_x(h, cam):
    # closest floor X the camera sees (bottom of the image)
    fx, fy, cx, cy = cam
    down = CAM_PITCH + np.arctan((h - cy)/fy)
    return CAM_X + CAM_H/np.tan(down)


def tape_mask(img, cam):
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    local = cv2.blur(g, (81, 81))   # rough floor brightness around each px
    m = ((g < DARK) & (g.astype(int) < local.astype(int) - CONTRAST)).astype(np.uint8)*255
    # nothing past the top down grid matters. cut it off so far tape cant join up w/ chair legs into one thick blob
    v_far = floor_to_img(GX1 + 0.2, 0.0, cam)[1]
    m[:max(0, int(v_far))] = 0
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))   # glue tape pieces w/ small gaps
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    dist = cv2.distanceTransform(m, cv2.DIST_L2, 3)
    half = tape_half_px(m.shape[0], cam)
    keep = np.zeros_like(m)
    for k in range(1, n):
        if st[k, cv2.CC_STAT_AREA] < MIN_AREA:
            continue
        x, y, w, h = st[k, :4]
        blob = lab[y:y+h, x:x+w] == k
        dd = np.where(blob, dist[y:y+h, x:x+w], 0)
        r = np.unravel_index(np.argmax(dd), dd.shape)[0] + y   # row of the thickest spot
        if dd.max() > THICK*half[r] + 2:   # too thick to be tape at that distance
            continue
        keep[y:y+h, x:x+w][blob] = 255
    return keep


def intrinsics(w, h, K=None, kw=None):
    # fx fy cx cy for a w x h image. K from camera_info (for a kw wide image) if we have it
    if K is not None:
        s = w/float(kw)
        return K[0]*s, K[4]*s, K[2]*s, K[5]*s
    f = (w/2)/np.tan(HFOV/2)
    return f, f, w/2, h/2


def floor_to_img(X, Y, cam):
    # car frame floor points -> pixel u, v (+ depth along the optical axis, <= 0 means behind the camera)
    fx, fy, cx, cy = cam
    c, s = np.cos(CAM_PITCH), np.sin(CAM_PITCH)
    px, py, pz = np.asarray(X) - CAM_X, np.asarray(Y), -CAM_H
    zc = px*c - pz*s                  # optical axis (pitched down)
    xc = -py                          # image right
    yc = -px*s - pz*c                 # image down
    return fx*xc/zc + cx, fy*yc/zc + cy, zc


_maps = {}


def top_down(mask, cam):
    # look up every floor grid cell in the image mask (rows = X far->near, cols = Y left->right)
    # cells the camera cant see come out 0
    key = (cam, CAM_PITCH, mask.shape)
    if key not in _maps:   # only once per camera
        nx, ny = int((GX1 - GX0)/RES), int(2*GY/RES)
        X, Y = np.meshgrid(GX1 - (np.arange(nx) + 0.5)*RES, GY - (np.arange(ny) + 0.5)*RES, indexing='ij')
        u, v, z = floor_to_img(X, Y, cam)
        bad = z < 0.05
        u[bad], v[bad] = -1, -1
        _maps.clear()
        _maps[key] = (u.astype(np.float32), v.astype(np.float32))
    mu, mv = _maps[key]
    return cv2.remap(mask, mu, mv, cv2.INTER_NEAREST, borderValue=0)


def walk(td, guess=None):
    # follow the tape on the top down grid. guess = (x, y, dx, dy) where the tape started last frame (car frame)
    # returns Nx2 points (X, Y) in the car frame, in order along the tape
    r, c = np.nonzero(td)
    if len(r) < 10:
        return np.zeros((0, 2))
    P = np.c_[GX1 - (r + 0.5)*RES, GY - (c + 0.5)*RES]   # cell -> X, Y
    if guess is None:
        g, gd = np.array([P[:, 0].min(), 0.0]), np.array([1.0, 0.0])   # first frame: closest tape straight ahead
    else:
        g, gd = np.array(guess[:2]), np.array(guess[2:])
    # start at the tape closest to the guess
    dg = np.hypot(*(P - g).T)
    if dg.min() > 0.15:
        return np.zeros((0, 2))
    cand = P[dg < dg.min() + 0.04]
    p = cand.mean(0)
    # start direction from the shape of that first bit, same way as last frame
    d = np.linalg.svd(cand - p)[2][0] if len(cand) > 10 else gd
    if d @ gd < 0:
        d = -d
    pts, L = [p], 0.0
    while L < MAXLEN:
        nxt = p + STEP*d
        q = P - p
        dist_g = np.hypot(*(P - nxt).T)
        ang = np.arccos(np.clip((q[:, 0]*d[0] + q[:, 1]*d[1])/(np.hypot(*q.T) + 1e-9), -1, 1))
        sel = (dist_g < REACH) & (ang < CONE)
        if sel.sum() < 3:
            break
        new = P[sel].mean(0)
        nd = (new - p)/(np.linalg.norm(new - p) + 1e-9)
        d = 0.5*d + 0.5*nd   # smooth the direction, tape pieces are a bit kinked
        d /= np.linalg.norm(d)
        L += np.linalg.norm(new - p)
        p = new
        pts.append(p)
    return np.array(pts)


def smooth_path(pts, n=40):
    # cubic fit of x(s), y(s) along arc length, gets rid of the kinks between tape pieces
    if len(pts) < 5:
        return pts
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]
    deg = 3 if len(pts) > 8 else 2
    ss = np.linspace(0, s[-1], n)
    return np.c_[np.polyval(np.polyfit(s, pts[:, 0], deg), ss), np.polyval(np.polyfit(s, pts[:, 1], deg), ss)]


def draw(img, mask, path, cam, target=None, text=''):
    out = img.copy()
    cnt, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(out, cnt, -1, (0, 255, 0), 2)   # tape edges
    if len(path) > 1:
        u, v, z = floor_to_img(path[:, 0], path[:, 1], cam)
        ok = z > 0.05
        pp = np.int32(np.c_[u[ok], v[ok]])
        cv2.polylines(out, [pp], False, (0, 0, 255), 3)   # path we think we're on
    if target is not None:
        u, v, z = floor_to_img(target[0], target[1], cam)
        if z > 0.05:
            cv2.circle(out, (int(u), int(v)), 7, (0, 255, 255), -1)
    if text:
        cv2.putText(out, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
    return out


def process(img, cam, guess=None):
    m = tape_mask(img, cam)
    pts = walk(top_down(m, cam), guess)
    return m, pts


if __name__ == '__main__':
    import sys
    fn = sys.argv[1]
    img = cv2.imread(fn)
    cam = intrinsics(img.shape[1], img.shape[0])
    m, pts = process(img, cam)
    print('tape px', int((m > 0).sum()), '  walked', len(pts), 'pts')
    cv2.imwrite(fn.replace('.jpg', '_mask.jpg'), m)
    cv2.imwrite(fn.replace('.jpg', '_overlay.jpg'), draw(img, m, smooth_path(pts), cam))

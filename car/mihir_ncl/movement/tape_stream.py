# step 3: camera stream w/ the tape detection drawn on it (green = tape edges, red = path it would follow)
# right side of the page = the raw mask, use it to tune DARK / CONTRAST etc in tape.py
# needs the camera running: ros2 launch rover_hardware robot_launch.py  (or camera.launch.py)
# doesnt move the car. ctrl+c to stop

import threading, time
import numpy as np
import carlink, tape

SAVE_EVERY = 0   # set to e.g. 5 to save a raw frame every 5 s into frames/ (for tuning tape.py on the laptop)


def loop():
    t_last, t_save = 0, 0
    while True:
        if S['img'] is None or S['t_img'] == t_last:
            time.sleep(0.005)
            continue
        t_last = S['t_img']
        img = S['img']
        cam = tape.intrinsics(img.shape[1], img.shape[0], S['K'], S['kw'])
        t0 = time.time()
        m, pts = tape.process(img, cam)
        path = tape.smooth_path(pts)
        txt = 'tape %d px  path %.2f m  %d ms' % ((m > 0).sum(), len(pts)*tape.STEP, (time.time() - t0)*1000)
        S['jpg'] = carlink.jpg(tape.draw(img, m, path, cam, text=txt))
        S['jpg2'] = carlink.jpg(m)
        if SAVE_EVERY and time.time() - t_save > SAVE_EVERY:
            import os, cv2
            os.makedirs('frames', exist_ok=True)
            cv2.imwrite('frames/%d.jpg' % time.time(), img)
            t_save = time.time()


S = carlink.S
node, pub = carlink.start()
threading.Thread(target=loop, daemon=True).start()
try:
    carlink.serve()
except (KeyboardInterrupt, SystemExit):
    pass
carlink.stop(node, pub)

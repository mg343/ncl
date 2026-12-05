# step 4: drive the car from the browser (hold w a s d) while the stream shows the tape detection
# so you can push it around the loop and see if it keeps picking up the path
# needs: ros2 launch rover_hardware robot_launch.py  (motors + camera)
# let go of the keys / close the tab -> stops within 0.3 s. ctrl+c in the terminal stops everything

import threading, time
import carlink, tape

V = 0.45       # [m/s] w/s, see teleop.py for why not slower
W = 3.3        # [rad/s] a/d
FRESH = 0.3    # [s] key cmds older than this -> stop
DT = 1/30.0


def vision():
    t_last = 0
    while True:
        if S['img'] is None or S['t_img'] == t_last:
            time.sleep(0.005)
            continue
        t_last = S['t_img']
        img = S['img']
        cam = tape.intrinsics(img.shape[1], img.shape[0], S['K'], S['kw'])
        m, pts = tape.process(img, cam)
        fresh = time.time() - S['t_key'] < FRESH
        txt = 'v %.2f w %.2f  path %.2f m  ' % (S['key_v']*V*fresh, S['key_w']*W*fresh, len(pts)*tape.STEP) + carlink.wheels()
        S['jpg'] = carlink.jpg(tape.draw(img, m, tape.smooth_path(pts), cam, text=txt))
        S['jpg2'] = carlink.jpg(m)


def drive():
    while not S.get('quit'):
        if time.time() - S['t_key'] < FRESH:
            carlink.send(pub, S['key_v']*V, S['key_w']*W)
        else:
            carlink.send(pub, 0, 0)
        time.sleep(DT)


S = carlink.S
node, pub = carlink.start()
threading.Thread(target=vision, daemon=True).start()
threading.Thread(target=drive, daemon=True).start()
try:
    carlink.serve(drive=True)
except (KeyboardInterrupt, SystemExit):
    pass
carlink.stop(node, pub)

# wheels-up motor tests for the measurements table (round 1). CAR ON THE BOX, wheels free
# direct duty through pigpiod (no ros), same pins as ros2_control.xacro. robot_launch.py cant be running
#   1. imu at rest 30 s          -> gyro bias + noise (D8, D9)
#   2. min duty, 1% steps up then down -> duty where the free wheels start / keep turning (M12)
#   3. speed vs duty 30..100%    -> free wheel speed (M2), encoder speed noise (D10)
#   4. spin down from 100%       -> coast, time constant (M7/R8 ratio, M13)
#   5. imu at rest 30 s again    -> drift (D9)
# how to run (on the pi):  python3 ~/mihir_ncl/movement/motor_tests.py
# ctrl+c / ssh drop -> motors off. raw counts saved to logs/motor_tests_<date>.csv

import sys, os, time, signal
import numpy as np
import pigpio, smbus

LEFT = (16, 20, 12)    # fwd, rev, en (pwm)
RIGHT = (6, 5, 13)
ENC = [('lf', 17, 4), ('lb', 22, 27), ('rf', 23, 24), ('rb', 25, 8)]
CPR = 1920        # edges per wheel turn (both channels, both edges, same as the old driver)
R = 0.0325        # wheel radius [m]
F_PWM = 1700      # [Hz]
DT = 0.01         # sample period [s]
IMU_BUS, IMU = 3, 0x68
T_IMU = 30        # [s]

pi = None
n = {k: 0 for k, a, b in ENC}
log = []   # t, duty, lf, lb, rf, rb


def stop(*a):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGHUP, stop)   # ssh drops -> still turn motors off


def drive(d):
    # both sides forward at duty d (0..1), d=0 -> off (coast, L298N enable low)
    for f, r, e in (LEFT, RIGHT):
        pi.write(r, 0)
        pi.write(f, 1 if d > 0 else 0)
        pi.hardware_PWM(e, F_PWM if d > 0 else 0, int(d*1e6))


def hold(d, T):
    # run at duty d for T s, log counts every DT. returns the rows
    drive(d)
    rows = []
    t0 = time.time()
    while time.time() - t0 < T:
        row = [time.time(), d] + [n[k] for k, a, b in ENC]
        rows.append(row)
        log.append(row)
        time.sleep(DT)
    return np.array(rows)


def speeds(rows):
    # mean wheel speed [rad/s] per wheel over the rows
    dt = rows[-1, 0] - rows[0, 0]
    return (rows[-1, 2:] - rows[0, 2:]) / CPR * 2*np.pi / dt


def imu_rest(bus, T):
    g = []
    t0 = time.time()
    while time.time() - t0 < T:
        d = bus.read_i2c_block_data(IMU, 0x43, 6)
        g.append([((d[2*i] << 8 | d[2*i+1]) ^ 0x8000) - 0x8000 for i in range(3)])
        time.sleep(DT)
    g = np.array(g) / 131.0   # +-250 deg/s range
    return g.mean(0), g.std(0), len(g)/T


try:
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit('cant connect to pigpiod')
    for f, r, e in (LEFT, RIGHT):
        for p in (f, r, e):
            pi.set_mode(p, pigpio.OUTPUT)
    drive(0)
    cbs = []
    for k, a, b in ENC:
        for p in (a, b):
            pi.set_mode(p, pigpio.INPUT)
            cbs.append(pi.callback(p, pigpio.EITHER_EDGE, lambda g, l, t, k=k: n.__setitem__(k, n[k]+1)))

    bus = smbus.SMBus(IMU_BUS)
    bus.write_byte_data(IMU, 0x6B, 0x00)   # wake up
    bus.write_byte_data(IMU, 0x1A, 0x00)   # dlpf 0 (256 Hz gyro bw, same as the car config)
    bus.write_byte_data(IMU, 0x1B, 0x00)   # +-250 deg/s
    time.sleep(0.2)

    # 1. imu at rest
    print('1. imu at rest %d s (motors off)' % T_IMU)
    m1, s1, fs = imu_rest(bus, T_IMU)
    print('   bias x y z  %.3f %.3f %.3f deg/s' % tuple(m1))
    print('   noise x y z %.3f %.3f %.3f deg/s rms  (%.0f Hz)' % (tuple(s1) + (fs,)))

    # 2. min duty. up in 1% steps until all 4 wheels turn, then back down until they stop
    print('2. min duty (free wheels)')
    start = {}
    d = 0.10
    while d <= 0.70 and len(start) < 4:
        rows = hold(d, 0.6)
        w = speeds(rows[len(rows)//2:])
        for i, (k, a, b) in enumerate(ENC):
            if k not in start and w[i] > 0.5:   # > ~0.08 turns/s
                start[k] = d
        d = round(d + 0.01, 2)
    print('   starts turning: ' + '  '.join('%s %d%%' % (k, start.get(k, -1)*100) for k, a, b in ENC))
    keep = {}
    d = round(d + 0.05, 2)
    hold(d, 1.0)
    while d >= 0.05:
        rows = hold(d, 0.6)
        w = speeds(rows[len(rows)//2:])
        for i, (k, a, b) in enumerate(ENC):
            if w[i] > 0.5:
                keep[k] = d   # lowest duty it was still turning at
        if all(w <= 0.5):
            break
        d = round(d - 0.01, 2)
    drive(0)
    print('   keeps turning down to: ' + '  '.join('%s %d%%' % (k, keep.get(k, -1)*100) for k, a, b in ENC))
    time.sleep(1.5)

    # 3. speed vs duty
    print('3. speed vs duty (free wheels, 2 s each, last 1 s)')
    print('   duty   lf     lb     rf     rb   [rad/s]   mean [m/s]  noise [m/s rms, 1/30 s windows]')
    for d in [0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]:
        rows = hold(d, 2.0)
        rows = rows[len(rows)//2:]
        w = speeds(rows)
        # speed in 30 Hz windows (what the car loop sees) -> spread
        k3 = 3   # 3 samples = 30 ms
        vw = (rows[k3:, 2:] - rows[:-k3, 2:]) / CPR * 2*np.pi / (rows[k3:, :1] - rows[:-k3, :1]) * R
        print('   %3d%%  %5.1f  %5.1f  %5.1f  %5.1f      %.3f        %.4f' % ((d*100,) + tuple(w) + (w.mean()*R, vw.std(0).mean())))

    # 4. spin down from 100% (still at 100 from step 3)
    print('4. spin down from 100% (coast)')
    rows = hold(0, 3.0)
    t = rows[:, 0] - rows[0, 0]
    k3 = 3
    tm = (t[k3:] + t[:-k3]) / 2
    w = (rows[k3:, 2:] - rows[:-k3, 2:]) / CPR * 2*np.pi / (t[k3:] - t[:-k3])[:, None]
    for i, (k, a, b) in enumerate(ENC):
        wi = w[:, i]
        w0 = wi[:3].mean()
        t_stop = tm[np.argmax(wi < 0.5)] if (wi < 0.5).any() else np.nan
        # time constant from where it drops to 1/e (fine if its mostly viscous)
        t_e = tm[np.argmax(wi < w0/np.e)] if (wi < w0/np.e).any() else np.nan
        print('   %s  w0 %.1f rad/s  1/e at %.2f s  stopped at %.2f s' % (k, w0, t_e, t_stop))
    time.sleep(1)

    # 5. imu again
    print('5. imu at rest %d s again' % T_IMU)
    m2, s2, fs = imu_rest(bus, T_IMU)
    print('   bias x y z  %.3f %.3f %.3f deg/s' % tuple(m2))
    print('   change in z bias %.3f deg/s over the session' % (m2[2] - m1[2]))
    print('done')
except KeyboardInterrupt:
    print('\nstopped early')
finally:
    if pi is not None and pi.connected:
        drive(0)
        pi.stop()
        print('motors off')
    if log:
        os.makedirs(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs'), exist_ok=True)
        fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', time.strftime('motor_tests_%m%d_%H%M%S.csv'))
        np.savetxt(fn, np.array(log), delimiter=',', header='t,duty,lf,lb,rf,rb', comments='', fmt='%.4f')
        print('saved ' + fn)

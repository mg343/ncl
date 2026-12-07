# step 0: once beigi gives access, actually use the motor/encoder/imu hardware before running the ros stack
# goes through pigpiod the same way the old driver does (LearningAdaptive DiffDrivePi.cpp), pins from ros2_control.xacro
#   1. connect to pigpiod (has to already be running, starts on boot)
#   2. motor pins -> outputs, set to OFF (fwd=rev=0, pwm 0)  -> can write gpio. motors dont move
#   3. encoders: turn each wheel by hand, counts should go up  -> can read gpio
#   4. i2c: imu who_am_i  -> can read i2c
#   5. ONLY w/ "spin": each side forward at 40% for 1 s, one at a time. WHEELS UP (car on the box)
#
# how to run (on the pi, robot_launch.py NOT running, it uses the same pins):
#   scp -r car/mihir_ncl/movement columbiacontrols@192.168.1.11:~/mihir_ncl/    (from the mac)
#   ssh columbiacontrols@192.168.1.11
#   python3 ~/mihir_ncl/movement/check_hw.py          # no motor movement
#   python3 ~/mihir_ncl/movement/check_hw.py spin     # + short wheel spin, car up on the box
# never uses sudo. ctrl+c anytime -> motors off

import sys, time
import pigpio, smbus

LEFT = (16, 20, 12)    # fwd, rev, en (pwm)
RIGHT = (6, 5, 13)
ENC = {'left front': (17, 4), 'left back': (22, 27), 'right front': (23, 24), 'right back': (25, 8)}
CPR = 1920     # counts per wheel turn (encoder config)
F_PWM = 1700   # [Hz] same as the ros driver
DUTY = 0.40    # spin test duty, just over the 38% min
T_ENC = 10     # [s] to turn the wheels by hand
SPIN = len(sys.argv) > 1 and sys.argv[1] == 'spin'

pi = None
cbs = []


def off():
    for f, r, e in (LEFT, RIGHT):
        pi.write(f, 0); pi.write(r, 0)
        pi.hardware_PWM(e, 0, 0)


def counts_str(n):
    return '   '.join('%s %d (%.2f turns)' % (k, n[k], n[k]/CPR) for k in ENC)


try:
    # 1. pigpiod
    print('1. pigpiod')
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit('   FAIL: cant connect to pigpiod (not running? should start on boot)')
    print('   ok, connected')

    # 2. motor pins -> off
    print('2. motor pins')
    for f, r, e in (LEFT, RIGHT):
        for p in (f, r, e):
            pi.set_mode(p, pigpio.OUTPUT)
    off()
    print('   ok, set to off (fwd/rev low, pwm 0)')

    # 3. encoders
    print('3. encoders: turn each wheel by hand now (%d s)' % T_ENC)
    n = {k: 0 for k in ENC}
    for k, (a, b) in ENC.items():
        pi.set_mode(a, pigpio.INPUT); pi.set_mode(b, pigpio.INPUT)
        for p in (a, b):
            cbs.append(pi.callback(p, pigpio.EITHER_EDGE, lambda g, l, t, k=k: n.__setitem__(k, n[k]+1)))
    for i in range(T_ENC):
        time.sleep(1)
        print('   ' + counts_str(n))
    for k in ENC:
        print('   %s %s' % ('ok  ' if n[k] > 0 else 'NONE', k))

    # 4. i2c
    print('4. i2c')
    bus = smbus.SMBus(3)   # imu bus, same as the old driver (/dev/i2c-3)
    try:
        who = bus.read_byte_data(0x68, 0x75)   # mpu6050 who_am_i, should be 0x68
        print('   imu who_am_i 0x%02x %s' % (who, 'ok' if who == 0x68 else '?? expected 0x68'))
    except OSError:
        print('   FAIL: no imu at 0x68')

    # 5. spin (only w/ arg)
    if SPIN:
        print('5. spin test: each side forward at %d%% for 1 s' % (DUTY*100))
        if input('   car up on the box, wheels free? type y: ').strip() != 'y':
            sys.exit('   skipped')
        for name, (f, r, e) in (('left', LEFT), ('right', RIGHT)):
            n = {k: 0 for k in ENC}
            pi.write(r, 0); pi.write(f, 1)
            pi.hardware_PWM(e, F_PWM, int(DUTY*1e6))
            time.sleep(1.0)
            off()
            time.sleep(0.5)
            print('   %s side: %s' % (name, counts_str(n)))
    else:
        print('5. spin test skipped (run w/ "spin" to do it)')

    print('done')
except KeyboardInterrupt:
    print('\nctrl+c')
finally:
    if pi is not None and pi.connected:
        off()
        for cb in cbs:
            cb.cancel()
        pi.stop()
        print('motors off')

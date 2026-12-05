# step 2: drive the car from the laptop keyboard (in the ssh terminal)
# car stack has to be running (other terminal):  ros2 launch rover_hardware robot_launch.py
# hold w/s = forward/back, a/d = turn, space = stop, q or ctrl+c = quit
# hold to drive: if no key comes in for HOLD s it stops (terminal only sees key repeats, not key up)
# (old repo has scripts/teleop.sh = teleop_twist_keyboard, but that one keeps going after you let go)

import sys, time, select, termios, tty, signal
import rclpy
from geometry_msgs.msg import Twist

V = 0.45     # [m/s] car wont run a wheel smoothly under ~0.4 m/s (any duty under 38% gets bumped to 38%, see ros2_control.xacro min_velocity)
W = 3.3      # [rad/s] spin in place -> each wheel 3.3*0.12 = 0.4 m/s, same reason
HOLD = 0.6   # [s] longer than the mac key repeat delay, otherwise it stutters
DT = 1/30.0
KEYS = {'w': (1, 0), 's': (-1, 0), 'a': (0, 1), 'd': (0, -1), 'q': None, ' ': (0, 0)}

rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
node = rclpy.create_node('mihir_teleop')
pub = node.create_publisher(Twist, '/rover_control/cmd_vel_unstamped', 10)


def send(v, w):
    c = Twist()
    c.linear.x, c.angular.z = float(v), float(w)
    pub.publish(c)


old = termios.tcgetattr(sys.stdin)
tty.setcbreak(sys.stdin.fileno())   # read keys one at a time, ctrl+c still works
print('hold w a s d to drive, space stop, q quit')
v = w = 0.0
t_key = 0
try:
    while True:
        if select.select([sys.stdin], [], [], DT)[0]:
            k = sys.stdin.read(1)
            if k == 'q':
                break
            if k in KEYS:
                v, w = KEYS[k][0]*V, KEYS[k][1]*W
                t_key = time.time()
        if time.time() - t_key > HOLD:
            v = w = 0.0
        send(v, w)
except (KeyboardInterrupt, SystemExit):
    pass
finally:
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
    for k in range(5):
        send(0, 0)
        time.sleep(0.05)
    print('\nstopped')
    node.destroy_node()
    rclpy.shutdown()

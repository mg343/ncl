# drive the taped 8 from the map only (track_map.csv, not in the repo), no camera
# start: car on the X center pointing down one arm. TURN = which way that arm's loop goes (left in all the 12/10 runs)
# pure pursuit on the map w/ wheel odom (turns scaled by YAW_K, skid steer turns less than the wheels say)
# slower + shorter lookahead where the 8 curves. runs until T_RUN or ctrl+c / stop.sh
# needs the car stack (robot_control.launch.py is enough)
#   python3 follow_figure8.py [seconds] [left|right]
# logs to logs/fig8_<time>.csv (t, x, y, th, v, w, cte)

import sys, os, time, signal
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from follow_tape import load_map, curvature, H, V_OUT, LA_K, DELAY, DS

T_RUN = float(sys.argv[1]) if len(sys.argv) > 1 else 30
TURN = sys.argv[2] if len(sys.argv) > 2 else 'left'
V = 0.5            # [m/s] on the straights
LOOKAHEAD = 0.35   # [m] on the straights
WMAX = 4.0         # [rad/s] sent
WSTEP = 0.2        # [rad/s] max change per step
YAW_K = 0.89       # car really turns this much of what the wheels say. calib_turn.py 12/11: odom 361 deg, really ~320
LA_MIN = 0.25      # [m] lookahead in the tips. 0.18 over steered
RATE = 30          # [Hz]
CMD_TOPIC = '/rover_control/cmd_vel_unstamped'
ODOM_TOPIC = '/rover_control/odom'

M = load_map()
if (M[100, 1] > 0) != (TURN == 'left'):
    M = M*[1, -1]
K = curvature(M)
N = len(M)

odo = {}


def odom_cb(m):
    q = m.pose.pose.orientation
    odo['t'] = time.time()
    odo['p'] = np.array([m.pose.pose.position.x, m.pose.pose.position.y, np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))])


def stop(*a):
    raise KeyboardInterrupt


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGHUP, stop)
signal.signal(signal.SIGINT, stop)

rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)   # else ctrl+c kills ros before the stop gets sent
node = rclpy.create_node('mihir_figure8')
node.create_subscription(Odometry, ODOM_TOPIC, odom_cb, 10)
pub = node.create_publisher(Twist, CMD_TOPIC, 10)


def send(v, w):
    m = Twist()
    m.linear.x, m.angular.z = float(v), float(w)
    pub.publish(m)


os.makedirs(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs'), exist_ok=True)
fn = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'logs', time.strftime('fig8_%m%d_%H%M%S.csv'))
log = open(fn, 'w')
log.write('t,x,y,th,v,w,cte,i\n')
print('logging to', fn, ' loop turns', TURN, ' YAW_K', YAW_K)

try:
    t_wait = time.time()
    while 'p' not in odo:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - t_wait > 5:
            sys.exit('no odom on ' + ODOM_TOPIC)
    o0 = odo['p'].copy()
    me = np.zeros(3)   # car pose in the map frame (start = X center, heading +x)
    last = o0.copy()
    i, w_prev = 0, 0.0
    t0 = time.time()
    print('going')
    while time.time() - t0 < T_RUN:
        tick = time.time()
        rclpy.spin_once(node, timeout_sec=0.0)
        n = odo['p']
        # odom step in the car frame, turn scaled
        c, s = np.cos(last[2]), np.sin(last[2])
        dx, dy = n[0] - last[0], n[1] - last[1]
        fwd, side = c*dx + s*dy, -s*dx + c*dy
        dth = (n[2] - last[2] + np.pi) % (2*np.pi) - np.pi
        hm = me[2] + YAW_K*dth/2
        me += [np.cos(hm)*fwd - np.sin(hm)*side, np.sin(hm)*fwd + np.cos(hm)*side, YAW_K*dth]
        last = n.copy()
        # where on the map. only forward (never back along the 8) and not too far, so it stays on its branch
        idx = np.arange(i, i + 40) % N
        i = idx[np.argmin(np.hypot(*(M[idx] - me[:2]).T))]
        a_, b_ = M[i], M[(i + 1) % N]
        dd = b_ - a_
        e = (dd[0]*(me[1] - a_[1]) - dd[1]*(me[0] - a_[0]))/(np.linalg.norm(dd) + 1e-9)
        # speed + lookahead from the curve ahead
        kap = K[(i + np.arange(0, 30)) % N].max()
        v = min(V, V_OUT/(1 + kap*H))
        la = np.clip(LOOKAHEAD/(1 + LA_K*kap), LA_MIN, LOOKAHEAD)
        # aim from where the car will be in DELAY
        ph = me[2] + w_prev*DELAY
        px, py = me[0] + v*DELAY*np.cos(me[2]), me[1] + v*DELAY*np.sin(me[2])
        ahead = M[(i + np.arange(0, 120)) % N]
        cx_, cy_ = np.cos(-ph), np.sin(-ph)
        rel = np.c_[cx_*(ahead[:, 0] - px) - cy_*(ahead[:, 1] - py), cy_*(ahead[:, 0] - px) + cx_*(ahead[:, 1] - py)]
        d = np.hypot(rel[:, 0], rel[:, 1])
        k = np.nonzero((d >= la) & (np.arange(len(d)) > np.argmin(d)))[0]
        tg = rel[k[0]] if len(k) else rel[-1]
        w = 2*v*np.sin(np.arctan2(tg[1], tg[0]))/np.hypot(*tg)
        w = w_prev + np.clip(w - w_prev, -WSTEP, WSTEP)
        w_prev = w
        send(v, np.clip(w/YAW_K, -WMAX, WMAX))
        log.write('%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.4f,%d\n' % (tick, me[0], me[1], me[2], v, w, e, i))
        time.sleep(max(0, 1.0/RATE - (time.time() - tick)))
except KeyboardInterrupt:
    print('stop')
finally:
    for k in range(5):
        send(0, 0)
        time.sleep(0.05)
    log.close()
    print('stopped. log:', fn)
    node.destroy_node()
    rclpy.shutdown()

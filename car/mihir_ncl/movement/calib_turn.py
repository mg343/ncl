# turn calibration: drive a tight left circle (like the tips of the 8) until wheel odom says TURN deg, then stop
# then look at how far the car really turned -> real / odom = YAW_K for follow_figure8.py
# car on the floor w/ ~1 m clear, note which way its facing first. needs the car stack (robot_control.launch.py)
#   python3 calib_turn.py [deg] [v m/s] [w rad/s]
# ctrl+c / stop.sh = stop

import sys, time, signal
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

TURN = float(sys.argv[1]) if len(sys.argv) > 1 else 360
V = float(sys.argv[2]) if len(sys.argv) > 2 else 0.35
W = float(sys.argv[3]) if len(sys.argv) > 3 else 1.3    # 0.35 / 1.3 = 0.27 m radius, about the tips
T_MAX = 15

odo = {}


def odom_cb(m):
    q = m.pose.pose.orientation
    odo['th'] = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))
    odo['xy'] = (m.pose.pose.position.x, m.pose.pose.position.y)


def stop(*a):
    raise KeyboardInterrupt


for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
    signal.signal(sg, stop)
rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
node = rclpy.create_node('mihir_calib_turn')
node.create_subscription(Odometry, '/rover_control/odom', odom_cb, 10)
pub = node.create_publisher(Twist, '/rover_control/cmd_vel_unstamped', 10)


def send(v, w):
    m = Twist()
    m.linear.x, m.angular.z = float(v), float(w)
    pub.publish(m)


turned = 0.0
try:
    t0 = time.time()
    while 'th' not in odo:
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - t0 > 5:
            sys.exit('no odom')
    last = odo['th']
    xy0 = odo['xy']
    t0 = time.time()
    while abs(turned) < np.radians(TURN) and time.time() - t0 < T_MAX:
        send(V, W)
        rclpy.spin_once(node, timeout_sec=0.03)
        d = (odo['th'] - last + np.pi) % (2*np.pi) - np.pi
        turned += d
        last = odo['th']
    print('odom says it turned %.0f deg in %.1f s (v %.2f w %.2f)' % (np.degrees(turned), time.time() - t0, V, W))
except KeyboardInterrupt:
    print('stopped early, odom turned %.0f deg' % np.degrees(turned))
finally:
    for k in range(5):
        send(0, 0)
        time.sleep(0.05)
    node.destroy_node()
    rclpy.shutdown()

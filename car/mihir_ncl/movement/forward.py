# step 1: drive straight forward for T seconds, then stop. thats it
# car stack has to be running (other terminal):  ros2 launch rover_hardware robot_launch.py
# ctrl+c stops early. car also stops by itself 0.5 s after cmds stop coming (cmd_vel_timeout)

import time, signal, sys
import rclpy
from geometry_msgs.msg import Twist

V = 0.45     # [m/s] car wont run a wheel smoothly under ~0.4 m/s (any duty under 38% gets bumped to 38%, see ros2_control.xacro min_velocity)
T = 2.0      # [s] -> ~0.8 m, leave room
DT = 1/30.0

rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
node = rclpy.create_node('mihir_forward')
pub = node.create_publisher(Twist, '/rover_control/cmd_vel_unstamped', 10)


def send(v):
    c = Twist()
    c.linear.x = float(v)
    pub.publish(c)


try:
    time.sleep(1.0)   # let the publisher connect
    print('forward %.1f m/s for %.1f s' % (V, T))
    t0 = time.time()
    while time.time() - t0 < T:
        send(V)
        time.sleep(DT)
except (KeyboardInterrupt, SystemExit):
    print('\nctrl+c')
finally:
    for k in range(5):
        send(0)
        time.sleep(0.05)
    print('stopped')
    node.destroy_node()
    rclpy.shutdown()

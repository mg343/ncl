# ros + web stuff shared by tape_stream.py, drive_stream.py, follow_tape.py
# - grabs camera frames (+ camera_info) and odom, publishes cmd_vel
# - serves a page on :8080 w/ the mjpeg stream (+ wasd keys if drive=True)

import threading, time, signal, sys
import numpy as np
import cv2
import rclpy
from sensor_msgs.msg import CompressedImage, CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Twist
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CMD_TOPIC = '/rover_control/cmd_vel_unstamped'
ODOM_TOPICS = ['/odometry/filtered', '/rover_control/odom']   # ekf (wheels + imu yaw) if sensors are up, else wheels only
PORT = 8080

S = {'img': None, 't_img': 0, 'K': None, 'kw': None, 'odom': {}, 'pid': None,
     'jpg': None, 'jpg2': None,      # what the stream shows (overlay, mask)
     'key_v': 0.0, 'key_w': 0.0, 't_key': 0}

PAGE = b'''<html><body style="background:#222;color:#ddd;font-family:sans-serif">
<img src="/stream" style="width:66%%"> <img src="/mask" style="width:32%%"><br>
%s
<script>
var keys = {};
function send() {
  var v = 0, w = 0;
  if (keys['w']) v += 1; if (keys['s']) v -= 1;
  if (keys['a']) w += 1; if (keys['d']) w -= 1;
  fetch('/key?v=' + v + '&w=' + w);
}
document.onkeydown = function(e) { keys[e.key] = true; };
document.onkeyup = function(e) { keys[e.key] = false; send(); };
setInterval(send, 100);   // keep telling the car, it stops if this stops
</script></body></html>'''


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/key'):
            if self.server.drive:
                q = dict(a.split('=') for a in self.path.split('?')[1].split('&'))
                S['key_v'], S['key_w'], S['t_key'] = float(q['v']), float(q['w']), time.time()
            self.send_response(200); self.end_headers()
            return
        if self.path in ('/stream', '/mask'):
            k = 'jpg' if self.path == '/stream' else 'jpg2'
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
            self.end_headers()
            try:
                while True:
                    if S[k]:
                        self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\n\r\n' + S[k] + b'\r\n')
                    time.sleep(0.05)
            except (BrokenPipeError, ConnectionResetError):
                pass  # tab closed
            return
        self.send_response(200)
        self.send_header('Content-Type', 'text/html')
        self.end_headers()
        msg = b'hold w a s d to drive (click the page first). let go = stop' if self.server.drive else b''
        self.wfile.write(PAGE % msg)

    def log_message(self, *a):
        pass


def start():
    # dont let ros grab ctrl+c (same as stream.py), kill -> clean exit too
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(0))
    node = rclpy.create_node('mihir_movement')

    def img_cb(m):
        # camera sometimes comes up at 60 fps (12/10 after a reboot). decoding all of them starves everything else
        # (follower got ~4 frames/s), so only take one every ~30 ms
        if time.time() - S['t_img'] < 0.028:
            return
        S['img'] = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        S['t_img'] = time.time()

    def info_cb(m):
        S['K'], S['kw'] = list(m.k), m.width

    def odom_cb(m, topic):
        q = m.pose.pose.orientation
        S['odom'][topic] = (time.time(), (m.pose.pose.position.x, m.pose.pose.position.y,
                            np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y**2 + q.z**2))))

    def pid_cb(m):
        S['pid'] = list(m.data)   # car's own wheel pid: left cmd, left measured, right cmd, right measured [m/s]

    node.create_subscription(CompressedImage, '/color/image/compressed', img_cb, 1)
    node.create_subscription(CameraInfo, '/color/camera_info', info_cb, 1)
    for tp in ODOM_TOPICS:
        node.create_subscription(Odometry, tp, lambda m, tp=tp: odom_cb(m, tp), 10)
    node.create_subscription(Float64MultiArray, '/pid_debug', pid_cb, 10)
    pub = node.create_publisher(Twist, CMD_TOPIC, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    return node, pub


def pose():
    # newest odom we trust (first in ODOM_TOPICS that is fresh), None if nothing
    for tp in ODOM_TOPICS:
        if tp in S['odom'] and time.time() - S['odom'][tp][0] < 0.3:
            return S['odom'][tp][1]
    return None


def wheels():
    # text for the overlay: wheel speeds the car asked for vs measured
    if S['pid'] is None:
        return ''
    lc, lm, rc, rm = S['pid'][:4]
    return 'L %.2f/%.2f R %.2f/%.2f' % (lc, lm, rc, rm)


def send(pub, v, w):
    c = Twist()
    c.linear.x, c.angular.z = float(v), float(w)
    pub.publish(c)


def jpg(img):
    return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()


def serve(drive=False):
    # blocks until ctrl+c. prints the link to open on the laptop
    import os, subprocess
    ip = os.environ.get('SSH_CONNECTION', '').split()
    ip = ip[2] if len(ip) > 2 else subprocess.getoutput("hostname -I | awk '{print $1}'")
    print('\nopen on mac:  http://%s:%d\n' % (ip, PORT))
    srv = ThreadingHTTPServer(('0.0.0.0', PORT), H)
    srv.drive = drive
    srv.daemon_threads = True
    srv.serve_forever()


def stop(node, pub):
    S['quit'] = True     # other threads stop sending
    time.sleep(0.1)
    for k in range(5):   # make sure the stop gets there
        send(pub, 0, 0)
        time.sleep(0.05)
    print('stopped')
    node.destroy_node()
    rclpy.shutdown()

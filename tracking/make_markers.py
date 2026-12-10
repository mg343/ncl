# printable aruco markers for the overhead cam: id 0 = car roof, 1-4 = floor (see FLOOR in track_video.py)
# one file per marker (markers/marker_<id>.png), fits on letter paper. print at 100% (no fit to page) -> black square is SIZE_CM across. check w/ a ruler
import os
import numpy as np, cv2

SIZE_CM = 10     # black square, has to match what track_video.py assumes (only matters for the heading noise)
DPI = 300
px = int(SIZE_CM / 2.54 * DPI)
D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
for i in range(5):
    m = cv2.aruco.generateImageMarker(D, i, px)
    m = cv2.copyMakeBorder(m, px//6, px//6, px//6, px//6, cv2.BORDER_CONSTANT, value=255)   # white quiet zone
    cv2.putText(m, 'id %d %s' % (i, 'CAR, top edge = forward' if i == 0 else 'floor'), (10, px//6 - 15), cv2.FONT_HERSHEY_SIMPLEX, 1.2, 0, 2)
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'markers')
    os.makedirs(d, exist_ok=True)
    cv2.imwrite(os.path.join(d, 'marker_%d.png' % i), m)
print('saved tracking/markers/marker_0..4.png  (%d dpi, print at 100%%, squares %d cm, %.1f in page width)' % (DPI, SIZE_CM, m.shape[1]/DPI))

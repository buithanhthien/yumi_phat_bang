#!/usr/bin/env python3
"""Tao anh AprilTag 36h11: python3 make_tag.py ID file.png

Anh gom 10x10 o: 8x8 o tag (ca vien den) va 1 o vien trang moi phia.
Tham so size cua apriltag_ros la canh VIEN DEN = 8/10 canh ca tam.
"""
import sys

import cv2
import numpy as np

CELL = 64
tag_id, out = int(sys.argv[1]), sys.argv[2]
d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
img = np.full((10 * CELL, 10 * CELL), 255, np.uint8)
# OpenCV < 4.7 (ban apt cua Ubuntu 24.04) dung ten ham cu drawMarker
draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
img[CELL:9 * CELL, CELL:9 * CELL] = draw(d, tag_id, 8 * CELL)
cv2.imwrite(out, cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))

#!/bin/sh
set -eu
cd /opt/apriltag-web
python3 -m venv --system-site-packages .venv
.venv/bin/python -c 'import cv2, numpy; print("OpenCV", cv2.__version__, "NumPy", numpy.__version__)'
.venv/bin/python -m pip install -r requirements-board.txt
sh deploy/build-native.sh
.venv/bin/python -m unittest -v test_app.py test_optimization.py test_performance.py test_latency.py test_units.py
install -m 644 deploy/apriltag-web.service /etc/systemd/system/apriltag-web.service
systemctl daemon-reload
systemctl enable apriltag-web
systemctl restart apriltag-web

#!/bin/sh
set -eu
systemctl disable --now apriltag-cpp
systemctl enable --now apriltag-web
systemctl --no-pager --full status apriltag-web

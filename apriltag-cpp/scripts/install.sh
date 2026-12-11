#!/bin/sh
set -eu
[ "$(id -u)" = 0 ] || { echo 'Run as root' >&2; exit 1; }
project=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
destination=/opt/apriltag-cpp
apt-get update
apt-get install -y build-essential cmake pkg-config libopencv-dev libapriltag-dev libcpp-httplib-dev nlohmann-json3-dev python3-venv
if [ "$project" != "$destination" ]; then
    mkdir -p "$destination"
    tar -C "$project" --exclude=./build --exclude=./config.json --exclude=./reports --exclude=./arm/calibration-venv -cf - . | tar -C "$destination" -xf -
fi
sh "$destination/scripts/build.sh"
if [ ! -e "$destination/config.json" ]; then
    if [ -n "${1:-}" ]; then "$destination/build/apriltag-cpp" --import-config "$1" --output "$destination/config.json"
    else cp "$destination/config.example.json" "$destination/config.json"; fi
fi
chmod 600 "$destination/config.json"
chmod +x "$destination"/scripts/*.sh
install -m 644 "$destination/deploy/apriltag-cpp.service" /etc/systemd/system/apriltag-cpp.service
/usr/bin/python3 -m venv "$destination/arm/calibration-venv"
"$destination/arm/calibration-venv/bin/pip" install --only-binary=:all: -r "$destination/arm/calibration/requirements.txt"
install -m 644 "$destination/deploy/aptag-arm-calibration.service" /etc/systemd/system/aptag-arm-calibration.service
systemctl daemon-reload
systemctl enable apriltag-cpp
echo 'Installed. Release the camera from other services before: systemctl start apriltag-cpp'

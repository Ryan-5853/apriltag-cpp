#!/bin/sh
set -eu
[ "$(id -u)" = 0 ] || { echo 'Run as root' >&2; exit 1; }
project=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
destination=/opt/apriltag-cpp
apt-get update
apt-get install -y build-essential cmake pkg-config libopencv-dev libapriltag-dev libcpp-httplib-dev nlohmann-json3-dev
if [ "$project" != "$destination" ]; then
    mkdir -p "$destination"
    tar -C "$project" --exclude=./build --exclude=./config.json --exclude=./reports -cf - . | tar -C "$destination" -xf -
fi
sh "$destination/scripts/build.sh"
if [ ! -e "$destination/config.json" ]; then
    if [ -n "${1:-}" ]; then "$destination/build/apriltag-cpp" --import-config "$1" --output "$destination/config.json"
    else cp "$destination/config.example.json" "$destination/config.json"; fi
fi
chmod 600 "$destination/config.json"
chmod +x "$destination"/scripts/*.sh
install -m 644 "$destination/deploy/apriltag-cpp.service" /etc/systemd/system/apriltag-cpp.service
systemctl daemon-reload
systemctl enable apriltag-cpp
echo 'Installed. Release the camera from other services before: systemctl start apriltag-cpp'

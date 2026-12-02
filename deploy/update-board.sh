#!/bin/bash
set -euo pipefail
cd /opt/apriltag-web
mkdir -p backups
backup="/opt/apriltag-web/backups/source-$(date +%Y%m%d-%H%M%S).tar.gz"
files=(app.py vision.py test_app.py benchmark.py static templates deploy README.md settings.json)
for extra in performance.py capture_linux.py coordinates.py units.py native; do
    if test -e "$extra"; then files+=("$extra"); fi
done
tar czf "$backup" "${files[@]}"
cp /etc/systemd/system/apriltag-web.service "$backup.service"
.venv/bin/python -c 'import json,sys,urllib.request as u; s=json.load(u.urlopen("http://127.0.0.1:5000/api/performance", timeout=10)); assert s["state"] != "running", "Performance test active; wait before deploying"; r=json.load(u.urlopen("http://127.0.0.1:5000/api/performance/report.json", timeout=10)) if s["state"] != "idle" else s; open(sys.argv[1]+".performance.json","w").write(json.dumps(r,indent=2))' "$backup"
rollback() {
    trap - ERR
    echo "Update failed; restoring $backup" >&2
    systemctl stop apriltag-web || true
    tar xzf "$backup"
    install -m 644 "$backup.service" /etc/systemd/system/apriltag-web.service
    systemctl daemon-reload
    systemctl restart apriltag-web
    exit 1
}
trap rollback ERR
systemctl stop apriltag-web
tar xzf optimization-bundle.tar.gz
sh deploy/build-native.sh
.venv/bin/python -X faulthandler -m unittest -v test_app.py test_optimization.py test_performance.py test_latency.py test_units.py
install -m 644 deploy/apriltag-web.service /etc/systemd/system/apriltag-web.service
systemctl daemon-reload
systemctl restart apriltag-web
sleep 5
.venv/bin/python -c 'import json, urllib.request as u; s=json.load(u.urlopen("http://127.0.0.1:5000/api/status", timeout=10)); assert s["running"], s; print("Camera online", s["fps"], "FPS")'
echo "Backup: $backup"

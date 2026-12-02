#!/bin/bash
set -euo pipefail
cd /opt/apriltag-web
mkdir -p backups
backup="/opt/apriltag-web/backups/millimetres-$(date +%Y%m%d-%H%M%S).tar.gz"
files=(app.py vision.py coordinates.py static/app.js templates/index.html README.md settings.json deploy test_latency.py)
for extra in units.py test_units.py; do test ! -e "$extra" || files+=("$extra"); done
tar czf "$backup" "${files[@]}"
settings_before=$(sha256sum settings.json)
.venv/bin/python -c 'import json,sys,urllib.request as u; s=json.load(u.urlopen("http://127.0.0.1:5000/api/performance",timeout=10)); assert s["state"] != "running", "A performance test is active"; r=json.load(u.urlopen("http://127.0.0.1:5000/api/performance/report.json",timeout=10)) if s["state"] != "idle" else s; open(sys.argv[1]+".performance.json","w").write(json.dumps(r,indent=2))' "$backup"
rollback() {
    trap - ERR
    systemctl stop apriltag-web || true
    tar xzf "$backup"
    systemctl start apriltag-web
    exit 1
}
trap rollback ERR
systemctl stop apriltag-web
tar xzf mm-update.tar.gz
.venv/bin/python -X faulthandler -m unittest -v test_app.py test_optimization.py test_performance.py test_latency.py test_units.py
test "$settings_before" = "$(sha256sum settings.json)"
systemctl start apriltag-web
sleep 4
.venv/bin/python -c 'import json,urllib.request as u; s=json.load(u.urlopen("http://127.0.0.1:5000/api/status",timeout=10)); assert s["running"],s; assert s["coordinate_unit"]=="mm" and s["coordinate_schema_version"]==2; print("Millimetre API online", s["config"]["tag_size_m"]*1000,"mm tag",s["config"]["calibrated"],"calibrated")'
echo "Settings preserved; backup: $backup"

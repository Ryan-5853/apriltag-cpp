"""Deployment transport; credentials are supplied through BOARD_PASSWORD."""
import argparse
import os
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent / '.deploy-tools'))
import paramiko

p = argparse.ArgumentParser()
p.add_argument('command', nargs='?', default='uname -a')
p.add_argument('--host', default=os.environ.get('BOARD_HOST', '192.168.31.147'))
p.add_argument('--upload', nargs=2, action='append', default=[])
p.add_argument('--download', nargs=2, action='append', default=[])
p.add_argument('--password', default=os.environ.get('BOARD_PASSWORD'))
args = p.parse_args()
client = paramiko.SSHClient()
client.load_host_keys(str(Path.home() / '.ssh' / 'known_hosts'))
client.set_missing_host_key_policy(paramiko.RejectPolicy())
client.connect(args.host, username='root', password=args.password,
               look_for_keys=False, allow_agent=False, timeout=15)
try:
    if args.upload or args.download:
        with client.open_sftp() as sftp:
            for local, remote in args.upload:
                sftp.put(local, remote)
            for remote, local in args.download:
                sftp.get(remote, local)
    _, stdout, stderr = client.exec_command(args.command, timeout=1800)
    import threading
    def output(stream, target):
        for line in stream:
            target.write(line)
            target.flush()
    err = threading.Thread(target=output, args=(stderr, sys.stderr))
    err.start()
    output(stdout, sys.stdout)
    err.join()
    sys.exit(stdout.channel.recv_exit_status())
finally:
    client.close()

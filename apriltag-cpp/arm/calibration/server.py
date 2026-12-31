"""Run the local calibration UI and JSON API."""

import argparse
import json
import os
import signal
import socket
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import serial

from arm import BAUD_RATES
from mocap_settings import MocapSettings
from spatial import TrackingUnavailable
from sts import ServoError
from vision_control import TAG_STREAM_PATH
from workflows import MAX_BUNDLE_BYTES, Workflows

ROOT = Path(__file__).resolve().parent
HOST = '127.0.0.1'
DEFAULT_TAG_URL = f'http://192.168.1.242:5001{TAG_STREAM_PATH}'
ASSETS = {
    '/': ('index.html', 'text/html'),
    '/app.js': ('app.js', 'text/javascript'),
    '/style.css': ('style.css', 'text/css'),
    '/spatial.js': ('spatial.js', 'text/javascript'),
    '/plane-control.js': ('plane-control.js', 'text/javascript'),
    '/yaw.js': ('yaw.js', 'text/javascript'),
    '/workflows.js': ('workflows.js', 'text/javascript'),
    '/vision.js': ('vision.js', 'text/javascript'),
    '/mocap-settings.js': ('mocap-settings.js', 'text/javascript'),
}
ACTIONS = {'connect', 'disconnect', 'begin', 'capture', 'save', 'cancel',
           'move', 'hold', 'grasp', 'simulate-position'}
SPATIAL_ACTIONS = {'origin', 'level', 'home', 'save-home', 'clear', 'limits', 'collect', 'lookup', 'stop'}
PLANE_ACTIONS = {'start', 'target', 'stop', 'supplement', 'calibrate', 'sparse', 'settings', 'register'}
YAW_ACTIONS = {'collect', 'query', 'start', 'target', 'follow', 'stop'}
VISION_ACTIONS = {'collect', 'query', 'start', 'target', 'follow', 'stop'}
WORKFLOW_ACTIONS = {'extend', 'create', 'select', 'import'}


class LocalHTTPServer(ThreadingHTTPServer):
    # On Windows SO_REUSEADDR can let another live server bind the same address.
    allow_reuse_address = os.name != 'nt'
    mocap_settings = None
    stopping = False

    def server_bind(self):
        if os.name == 'nt':
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, payload, content_type='application/json', *, filename=None):
        raw = (json.dumps(payload, ensure_ascii=False).encode('utf-8')
               if content_type == 'application/json' else payload)
        self.send_response(code)
        self.send_header('Content-Type', f'{content_type}; charset=utf-8')
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        if filename:
            self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
        self.send_header('X-Content-Type-Options', 'nosniff')
        ancestors = "'self'" if self.server.mocap_settings is not None else "'none'"
        self.send_header('Content-Security-Policy',
                         f"default-src 'self'; frame-ancestors {ancestors}; form-action 'self'")
        self.end_headers()
        try:
            self.wfile.write(raw)
        except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
            pass

    def local_request(self):
        if self.server.stopping:
            self.reply(503, {'error': '机械臂标定服务正在停止'})
            return False
        host = self.headers.get('Host')
        port = self.server.server_port
        origin = self.headers.get('Origin')
        if host in (f'{HOST}:{port}', f'localhost:{port}') and origin in (None, f'http://{host}'):
            return True
        self.reply(403, {'error': '请从本机界面发起请求'})
        return False

    def log_request(self, code='-', size='-'):
        if str(code) != '200' or self.path.partition('?')[0] not in ('/health', '/api/state', '/api/ports', '/api/spatial',
                                                  '/api/spatial/live', '/api/plane', '/api/plane/target',
                                                  '/api/yaw', '/api/yaw/target', '/api/vision', '/api/vision/target',
                                                  '/api/vision/live', '/api/vision/slice'):
            super().log_request(code, size)

    def do_GET(self):
        if not self.local_request():
            return
        if self.path == '/health':
            self.reply(200, {'running': True})
            return
        if self.path in ASSETS:
            name, content_type = ASSETS[self.path]
            self.reply(200, (ROOT / 'web' / name).read_bytes(), content_type)
            return
        workflows = self.server.workflows
        filename = None
        try:
            route = urlsplit(self.path)
            with workflows.lock:
                self.check_workflow(workflows)
                if self.path == '/api/workflows/export':
                    payload = workflows.export()
                    filename = f'calibration-{workflows.active}.json'
                elif self.path == '/api/spatial/live':
                    spatial = workflows.runtime.spatial
                elif route.path in ('/api/vision/live', '/api/vision/slice'):
                    vision = workflows.runtime.vision
                else:
                    payload = self.get_state(workflows)
            if self.path == '/api/spatial/live':
                try:
                    payload = {'pose': spatial.live_pose()}
                except TrackingUnavailable as exc:
                    payload = {'pose': None, 'waiting': True, 'error': str(exc)}
                except (OSError, ValueError, KeyError, TypeError) as exc:
                    payload = {'pose': None, 'error': str(exc)}
            elif route.path == '/api/vision/live':
                payload = vision.live_tag()
            elif route.path == '/api/vision/slice':
                heights = parse_qs(route.query).get('height_mm', [])
                if len(heights) != 1:
                    raise ValueError('请提供一个切片高度 height_mm')
                payload = vision.slice_at(float(heights[0]))
        except ServoError as exc:
            self.reply(409, {'error': str(exc)})
        except ValueError as exc:
            self.reply(400, {'error': str(exc)})
        except OSError as exc:
            self.reply(503, {'error': f'本地读写失败：{exc}'})
        else:
            if payload is None:
                self.reply(404, {'error': '地址不存在'})
            else:
                self.reply(200, payload, filename=filename)

    def check_workflow(self, workflows):
        if self.server.stopping:
            raise ServoError('机械臂标定服务正在停止')
        epoch = self.headers.get('X-Workflow-Epoch')
        if epoch is not None and epoch != workflows.epoch:
            raise ServoError('机械臂实例已切换，请刷新页面')

    def get_state(self, workflows):
        runtime = workflows.runtime
        arm = runtime.arm
        if self.path == '/api/workflows':
            return workflows.status()
        if self.path == '/api/mocap' and self.server.mocap_settings is not None:
            return self.server.mocap_settings.settings
        if self.path == '/api/ports':
            return dict(ports=arm.ports(), baud_rates=BAUD_RATES)
        if self.path == '/api/spatial':
            return runtime.spatial.state()
        if self.path == '/api/plane':
            return runtime.plane.status()
        if self.path == '/api/yaw':
            return runtime.yaw.status()
        if self.path == '/api/vision':
            return runtime.vision.status()
        if self.path == '/api/state':
            with arm.lock:
                state = dict(arm.state(), workflow=workflows.status(), calibration_file=arm.path.name)
                # Copy the mutable draft before releasing the lock to send the response.
                if state['draft']:
                    state['draft'] = state['draft'].copy()
            return state

    def do_POST(self):
        if not self.local_request():
            return
        action = self.path.removeprefix('/api/')
        spatial_action = action.removeprefix('spatial/')
        is_spatial = action.startswith('spatial/') and spatial_action in SPATIAL_ACTIONS
        plane_action = action.removeprefix('plane/')
        is_plane = action.startswith('plane/') and plane_action in PLANE_ACTIONS
        yaw_action = action.removeprefix('yaw/')
        is_yaw = action.startswith('yaw/') and yaw_action in YAW_ACTIONS
        vision_action = action.removeprefix('vision/')
        is_vision = action.startswith('vision/') and vision_action in VISION_ACTIONS
        workflow_action = action.removeprefix('workflows/')
        is_workflow = action.startswith('workflows/') and workflow_action in WORKFLOW_ACTIONS
        is_mocap = action == 'mocap' and self.server.mocap_settings is not None
        workflows = self.server.workflows
        if (self.path != f'/api/{action}'
                or not (action in ACTIONS or is_spatial or is_plane or is_yaw or is_workflow or is_vision or is_mocap)
                or (action == 'simulate-position' and not workflows.simulate)):
            self.reply(404, {'error': '操作不存在'})
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            importing = is_workflow and workflow_action == 'import'
            if not 0 < size <= (MAX_BUNDLE_BYTES if importing else 4096):
                raise ValueError('请求体为空或超过允许的大小')
            if self.headers.get_content_type() != 'application/json':
                raise ValueError('需要 JSON 请求体')
            self.connection.settimeout(10 if importing else 3)
            body = json.loads(self.rfile.read(size))
            if not isinstance(body, dict):
                raise ValueError('请求体必须是对象')
            with workflows.lock:
                self.check_workflow(workflows)
                runtime = workflows.runtime
                if is_mocap:
                    runtime.require_idle()
                    answer = self.server.mocap_settings.save(body)
                elif is_workflow:
                    handler = workflows.import_bundle if importing else getattr(workflows, workflow_action)
                    answer = handler(body)
                elif is_plane:
                    answer = getattr(runtime.plane, plane_action)(body)
                elif is_yaw:
                    answer = getattr(runtime.yaw, yaw_action)(body)
                elif is_vision:
                    answer = getattr(runtime.vision, vision_action)(body)
                elif is_spatial:
                    answer = (runtime.spatial.lookup(body.get('ticks')) if spatial_action == 'lookup'
                              else runtime.spatial.command(spatial_action, body))
                else:
                    arm = runtime.arm
                    with arm.lock:
                        try:
                            arm.command(action, body)
                        except serial.SerialException as exc:
                            arm.disconnect(f'串口异常：{exc}')
                            raise
                    answer = None
        except (ValueError, TimeoutError) as exc:
            self.reply(400, {'error': str(exc)})
        except ServoError as exc:
            self.reply(409, {'error': str(exc)})
        except serial.SerialException as exc:
            self.reply(503, {'error': f'串口异常：{exc}'})
        except OSError as exc:
            self.reply(500, {'error': f'本地读写失败：{exc}'})
        except RecursionError:
            self.reply(400, {'error': 'JSON 请求体嵌套过深'})
        else:
            self.reply(200, answer if answer is not None else {'ok': True})


def mocap_endpoint(server):
    if not server:
        return None
    parsed = urlsplit(server)
    if (parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username is not None
            or parsed.path not in ('', '/') or parsed.query or parsed.fragment or parsed.port == 0):
        raise ValueError('动捕服务器须是 HTTP(S) 主机地址，可附端口')
    return f'{parsed.scheme}://{parsed.netloc}/api/v1/poses'


def tag_endpoint(url):
    if url:
        parsed = urlsplit(url)
        if (parsed.scheme not in ('http', 'https') or not parsed.hostname or parsed.username is not None
                or parsed.fragment or parsed.port == 0 or any(character.isspace() for character in url)):
            raise ValueError('Tag 识别接口须是 HTTP(S) URL')
        if parsed.path in ('', '/') and not parsed.query:
            return parsed._replace(path=TAG_STREAM_PATH).geturl()
    return url


def notify_ready():
    address = os.environ.get('NOTIFY_SOCKET')
    if address:
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notify:
            notify.sendto(b'READY=1', '\0' + address[1:] if address.startswith('@') else address)


def main():
    parser = argparse.ArgumentParser(description='SO-ARM101 本地标定程序')
    parser.add_argument('--simulate', action='store_true', help='使用模拟总线和独立的标定文件')
    parser.add_argument('--open', action='store_true', help='服务启动后打开默认浏览器')
    parser.add_argument('--port', default=8765, type=int, help='本地 HTTP 端口')
    parser.add_argument('--data-dir', type=Path, default=ROOT, help='标定文件和机械臂实例目录')
    parser.add_argument('--mocap-server', help='本机使用的动捕服务器地址，例如 http://192.168.31.23:8080')
    parser.add_argument('--tag-url', help=f'Tag 检测 SSE 或 HTTP JSON 接口，真机默认 {DEFAULT_TAG_URL}')
    parser.add_argument('--embedded', action='store_true', help='在 aptag 页面内运行并启用动捕 SSE 设置')
    parser.add_argument('--optical-frame', help='给本机检测流指定原标定使用的光学坐标系标识')
    args = parser.parse_args()
    server = workflows = settings = None
    try:
        server = LocalHTTPServer((HOST, args.port), Handler)
        if args.embedded:
            settings = MocapSettings(args.data_dir / 'mocap-settings.json')
        default_url = 'http://127.0.0.1:5001' if args.embedded else DEFAULT_TAG_URL
        tag_url = args.tag_url or (None if args.simulate else default_url)
        workflows = Workflows(args.data_dir.resolve(), args.simulate, mocap_endpoint(args.mocap_server),
                              tag_endpoint(tag_url), mocap_source=settings, optical_frame=args.optical_frame)
        server.workflows = workflows
        server.mocap_settings = settings
    except (ValueError, OSError, KeyError, TypeError, AttributeError) as exc:
        if server is not None:
            server.server_close()
        if workflows is not None:
            workflows.runtime.close()
        if server is None and isinstance(exc, OSError):
            parser.exit(1, f'无法监听本机端口 {args.port}。请先退出占用该端口的服务，或用 --port 更换端口。\n{exc}\n')
        parser.exit(1, f'{exc}\n')
    url = f'http://{HOST}:{server.server_port}'
    print(f'SO-ARM101   {url}   {workflows.catalog["instances"][workflows.active]}', flush=True)
    if args.open:
        threading.Thread(target=webbrowser.open, args=(url,), daemon=True).start()
    def stop(_signal, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        notify_ready()
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.stopping = True
        try:
            with workflows.lock:
                workflows.runtime.close()
        finally:
            if settings is not None:
                settings.close_stream()
            server.server_close()


if __name__ == '__main__':
    main()

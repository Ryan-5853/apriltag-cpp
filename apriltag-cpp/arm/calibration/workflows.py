"""Store and exchange isolated calibration state for multiple SO-ARM101 arms."""

import json
import threading
import time
from uuid import UUID, uuid4

from arm import Arm, atomic_json
from plane_calibration import calibration_settings
from plane_control import PlaneControl
from plane_inverse import PlaneInverse
from static_spatial import StaticSpatial, sampling_plan
from sts import ServoError
from vision_control import VisionControl, load_vision
from yaw_control import YawControl
from yaw_model import SpaceInverse

FORMAT = 'so-arm101-calibration'
VERSION = 1
DEFAULT = 'default'
DEFAULT_NAME = '默认机械臂'
FILES = ('calibration', 'spatial.static', 'spatial.inverse', 'spatial.supplemental',
         'spatial.automatic', 'spatial.yaw-slices', 'spatial.yaw-space', 'spatial.vision')
MAX_BUNDLE_BYTES = 64 * 1024 * 1024


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def instance_name(name):
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 60 or not name.isprintable():
        raise ValueError('机械臂名称须为 1–60 个可显示字符')
    return name.strip()


def validate_catalog(catalog):
    if not isinstance(catalog, dict) or type(catalog.get('version')) is not int or catalog['version'] != VERSION:
        raise ValueError('机械臂实例目录的版本不受支持')
    instances = catalog['instances']
    if not isinstance(instances, dict) or DEFAULT not in instances or catalog['active'] not in instances:
        raise ValueError('机械臂实例目录无效')
    for key, name in instances.items():
        if key != DEFAULT and UUID(key).hex != key:
            raise ValueError('机械臂实例 ID 无效')
        instance_name(name)


class WorkflowRuntime:
    def __init__(self, path, simulate, mocap_url, tag_url, mocap_source=None, optical_frame=None):
        self.arm = Arm(path('calibration'), simulate=simulate)
        self.spatial = StaticSpatial(self.arm, path('spatial.static'), mocap_url=mocap_url)
        self.plane = PlaneControl(self.arm, self.spatial, path('spatial.inverse'))
        self.yaw = YawControl(self.arm, self.plane.calibration_reference,
                              path('spatial.yaw-slices'), path('spatial.yaw-space'), mocap_url=mocap_url)
        self.vision = VisionControl(self.arm, self.yaw, path('spatial.vision'), tag_url=tag_url, mocap_url=mocap_url,
                                    automatic_path=self.plane.automatic_path, optical_frame=optical_frame)
        for controller in (self.spatial, self.yaw, self.vision):
            controller.mocap_source = mocap_source
        self.stop = threading.Event()
        self.poller = threading.Thread(target=self.arm.poll, args=(self.stop,), daemon=True)
        self.poller.start()

    def require_idle(self, *, disconnected=False):
        with self.arm.lock:
            if self.arm.spatial_busy or self.arm.draft or self.spatial.job or self.yaw.worker:
                raise ValueError('请先结束运行中的空间任务，并保存或取消手动舵机标定')
            if disconnected and self.arm.bus:
                raise ValueError('请先断开串口，再切换机械臂实例')

    def close(self):
        for controller in (self.vision, self.yaw, self.plane):
            try:
                controller.close()
            except (OSError, ServoError) as exc:
                print(exc, flush=True)
        self.spatial.cancel.set()
        while self.spatial.job:
            time.sleep(.05)
        self.stop.set()
        self.poller.join()
        with self.arm.lock:
            self.arm.disconnect()


class Workflows:
    def __init__(self, root, simulate=False, mocap_url=None, tag_url=None, *,
                 mocap_source=None, optical_frame=None):
        self.lock = threading.RLock()
        self.root = root
        self.simulate, self.mocap_url, self.tag_url = simulate, mocap_url, tag_url
        self.mocap_source, self.optical_frame = mocap_source, optical_frame
        self.mode = 'simulate' if simulate else 'real'
        self.suffix = '.sim.json' if simulate else '.json'
        self.directory = root / '.workflows' / self.mode
        self.directory.mkdir(parents=True, exist_ok=True)
        self.catalog_path = self.directory / 'catalog.json'
        self.catalog = dict(version=VERSION, active=DEFAULT, instances={DEFAULT: DEFAULT_NAME})
        if self.catalog_path.exists():
            self.catalog = read_json(self.catalog_path)
        validate_catalog(self.catalog)
        self.runtime = self.open(self.catalog['active'])
        self.epoch = uuid4().hex

    @property
    def active(self):
        return self.catalog['active']

    def path(self, key, stem):
        folder = self.root if key == DEFAULT else self.directory / key
        return folder / (stem + self.suffix)

    def open(self, key):
        if key != DEFAULT and not (self.directory / key).is_dir():
            raise ValueError('机械臂实例的数据目录不存在')
        return WorkflowRuntime(lambda stem: self.path(key, stem), self.simulate, self.mocap_url, self.tag_url,
                               self.mocap_source, self.optical_frame)

    def status(self):
        return dict(active=self.active, epoch=self.epoch, mode=self.mode,
                    instances=[dict(id=key, name=name) for key, name in self.catalog['instances'].items()])

    def save_catalog(self, catalog):
        atomic_json(self.catalog_path, catalog)
        self.catalog = catalog

    def select(self, body):
        key = body.get('id')
        if not isinstance(key, str) or key not in self.catalog['instances']:
            raise ValueError('机械臂实例不存在')
        if key != self.active:
            self.runtime.require_idle(disconnected=True)
            replacement = self.open(key)
            try:
                self.save_catalog(dict(self.catalog, active=key))
            except OSError:
                replacement.close()
                raise
            previous, self.runtime = self.runtime, replacement
            self.epoch = uuid4().hex
            previous.close()
        return self.status()

    def add(self, name, files):
        key = uuid4().hex
        directory = self.directory / key
        directory.mkdir()
        try:
            for stem, data in files.items():
                atomic_json(self.path(key, stem), data)
            if files:
                self.validate_state(key, files)
            self.save_catalog(dict(self.catalog, instances=dict(self.catalog['instances'], **{key: name})))
        except (OSError, ValueError, TypeError, KeyError, IndexError, OverflowError, AttributeError):
            for stem in files:
                self.path(key, stem).unlink(missing_ok=True)
            directory.rmdir()
            raise
        return dict(self.status(), added=key)

    def create(self, body):
        return self.add(instance_name(body.get('name')), {})

    def export(self):
        self.runtime.require_idle()
        files = {}
        for stem in FILES:
            try:
                files[stem] = read_json(self.path(self.active, stem))
            except FileNotFoundError:
                continue
        return dict(format=FORMAT, version=VERSION, mode=self.mode,
                    name=self.catalog['instances'][self.active], files=files)

    def import_bundle(self, bundle):
        if (not isinstance(bundle, dict) or bundle.get('format') != FORMAT
                or type(bundle.get('version')) is not int or bundle['version'] != VERSION):
            raise ValueError('需要版本受支持的 SO-ARM101 标定工作流文件')
        if bundle.get('mode') != self.mode:
            raise ValueError('导入文件的真机或模拟模式与当前服务不一致')
        name = instance_name(bundle.get('name'))
        files = bundle.get('files')
        if (not isinstance(files, dict) or files.keys() - set(FILES)
                or any(not isinstance(data, dict) for data in files.values())):
            raise ValueError('工作流包含未知或无效的标定记录')
        try:
            json.dumps(bundle, allow_nan=False)
            existing = self.catalog['instances'].values()
            original, number = name, 1
            while name in existing:
                number += 1
                suffix = f' ({number})'
                name = original[:60 - len(suffix)] + suffix
            return self.add(name, files)
        except (ValueError, TypeError, KeyError, IndexError, OverflowError, AttributeError) as exc:
            raise ValueError(f'标定工作流文件无效：{exc}') from exc

    def validate_state(self, key, files):
        arm = Arm(self.path(key, 'calibration'), simulate=self.simulate)
        static = StaticSpatial(arm, self.path(key, 'spatial.static'))
        capture = static.data
        origin, level, settings = (capture[name] for name in ('origin', 'level', 'settings'))
        if capture['coordinate_frame'] not in ('mocap_world', 'legacy_rotated_z_180'):
            raise ValueError('静态采样的坐标系无效')
        if capture.get('automatic_settings') is not None:
            calibration_settings(capture['automatic_settings'], validate_grid=False)
        if origin is not None:
            validate_origin(origin)
        mounted = capture.get('mocap_origin')
        if mounted is not None:
            if origin is None:
                raise ValueError('重新采集的动捕原点缺少原标定参考')
            vector(mounted['position'], 3)
            vector(mounted['quaternion'], 4)
            int(mounted['timestamp_us'])
        if level is not None:
            vector(level['quaternion'], 4)
            int(level['timestamp_us'])
        mounted_level = capture.get('mocap_level')
        if mounted_level is not None:
            vector(mounted_level['quaternion'], 4)
            int(mounted_level['timestamp_us'])
        rows, centers = capture['samples'], capture['centers']
        if not isinstance(rows, list) or not isinstance(centers, list) or type(capture['complete']) is not bool:
            raise ValueError('静态采样记录无效')
        if settings is not None:
            _, (shoulders, elbows), offsets, _ = sampling_plan(settings, origin['signature'])
            total = len(shoulders) * len(elbows) * len(offsets)
            if (len(rows) > total
                    or len(centers) != (len(rows) + len(offsets) - 1) // len(offsets)
                    or (capture['complete'] and len(rows) != total)):
                raise ValueError('静态采样进度与采样参数不匹配')
        elif rows or centers or capture['complete']:
            raise ValueError('静态采样缺少采样参数')
        for row in rows:
            validate_sample(row, 3)
        for stem in ('spatial.supplemental', 'spatial.automatic'):
            if stem in files:
                for row in files[stem]['samples']:
                    validate_sample(row, 3)
                    vector(row['command_ticks'], 3)
        if 'spatial.automatic' in files:
            auto = files['spatial.automatic']
            validate_mls(auto['method'])
            for bounds in auto['rectangles']:
                calibration_settings(dict(bounds_uv_mm=bounds), validate_grid=False)
            if auto.get('last_summary'):
                bounds = auto['last_summary']['bounds_uv_mm']
                calibration_settings(dict(bounds_uv_mm=bounds), validate_grid=False)
                run_key = auto['last_summary'].get('run_key', json.dumps(bounds))
                if not isinstance(auto['runs'][run_key]['outcomes'], dict):
                    raise ValueError('自动标定的网格进度无效')
            for index in auto['replacements'].values():
                if type(index) is not int or not 0 <= index < len(auto['samples']):
                    raise ValueError('自动标定的替换样本索引无效')
        inverse = None
        if 'spatial.inverse' in files:
            model = files['spatial.inverse']
            inverse = PlaneInverse(model)
            vector(inverse.lo.tolist(), 3)
            vector(inverse.hi.tolist(), 3)
            for name in ('origin_xyz_mm', 'u_axis', 'v_axis'):
                vector(model['plane'][name], 3)
            validate_mls(model['mls'])
            if inverse.points.shape != (len(model['sources']), 2) or inverse.commands.shape != (len(inverse.points), 3):
                raise ValueError('平面模型的拟合样本无效')
            for limits in model['domain']['bounds_uv_mm']:
                vector(limits, 2)
        for stem, field in (('spatial.yaw-slices', 'samples'), ('spatial.yaw-space', 'slices')):
            model = YawControl.load(self.path(key, stem), field)
            if model is not None:
                validate_origin(model['reference']['origin'])
                settings = model['settings']
                vector(settings['range'], 2)
                if type(settings['count']) is not int or type(settings['points_per_slice']) is not int:
                    raise ValueError('Yaw 采样参数无效')
                if field == 'samples':
                    for row in model[field]:
                        validate_sample(row, 6)
                    for point in model['points']:
                        vector(point['uv_mm'], 2)
                        vector(point['command_ticks'], 3)
                    vector(model['yaw_ticks'], settings['count'])
                else:
                    vector(model['pivot_xy_mm'], 2)
                    for row in model[field]:
                        vector(row['normal_xy'], 2)
                    if inverse is not None:
                        SpaceInverse(model, inverse)
        if 'spatial.vision' in files:
            load_vision(self.path(key, 'spatial.vision'))


def vector(values, size):
    if (not isinstance(values, list) or len(values) != size
            or any(type(value) not in (int, float) for value in values)):
        raise ValueError('标定记录中的坐标或关节值格式无效')


def validate_origin(origin):
    vector(origin['position'], 3)
    vector(origin['quaternion'], 4)
    vector(origin['ticks'], 3)
    vector(origin['fixed_ticks'], 3)
    int(origin['timestamp_us'])
    if not isinstance(origin['signature'], list) or len(origin['signature']) != 6:
        raise ValueError('原点缺少六轴标定记录')


def validate_sample(row, axes):
    vector(row['position'], 3)
    vector(row['quaternion'], 4)
    vector(row['ticks'], axes)
    int(row['timestamp_us'])


def validate_mls(method):
    if any(type(method[key]) not in (int, float) or method[key] <= 0
           for key in ('gaussian_bandwidth_mm', 'ridge')):
        raise ValueError('MLS 模型参数无效')

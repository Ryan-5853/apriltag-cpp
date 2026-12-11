const $ = id => document.getElementById(id);
const livePanel = $('panel-overview'), feed = $('feed');
const video = feed.parentElement;
let cameraRunning = null, cameraPending = false, cameraRevision = 0;
let streamOpen = false, coordinateStreamLive = false, statusAvailable = false, latestCoordinates, lastStatus;
let coordinateRenderPending = false, previewImageReady = false, previewFailed = false;

async function post(url, data) {
  systemLog.event('command', {path:url, event:'request'});
  try {
    const r = await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'},
      body:JSON.stringify(data || {}), signal:AbortSignal.timeout(18000)});
    const j = await r.json().catch(() => null);
    if (!r.ok || j == null) throw Error(j?.error || '板卡返回异常响应（HTTP ' + r.status + '）');
    systemLog.event('command', {path:url, event:'success', response:j});
    return j;
  } catch (e) {
    systemLog.event('command', {path:url, event:'error', error:e.message});
    if (e.name === 'TimeoutError' || e instanceof TypeError) throw Error('板卡未确认操作，请检查连接和当前状态。');
    throw e;
  }
}

function updateCameraButtons() {
  $('start').disabled = cameraPending || cameraRunning !== false;
  $('stop').disabled = cameraPending || cameraRunning === false || (!statusAvailable && !coordinateStreamLive);
}

function setCameraState(running) {
  const changed = cameraRunning !== running;
  cameraRunning = running;
  workspace.show('badge', running === null ? '相机状态未知' : running ? '相机在线' : '相机已停止',
    running === null ? 'error' : running ? 'ok' : '');
  updateCameraButtons();
  if (changed) {
    updatePreview();
    document.dispatchEvent(new CustomEvent('camerastatechange', {detail:running}));
  }
}

function emptyRow(body, columns, text) {
  const cell = body.insertRow().insertCell();
  cell.colSpan = columns;
  cell.textContent = text;
}

function renderCoordinates(s) {
  const tags = s.running ? s.tags || [] : [];
  workspace.show('message', s.message || (s.running ? '相机运行中' : '相机已停止'));
  workspace.show('count', s.running && !s.deadline_starved ? String(tags.length) : '—');
  const body = $('tags'); body.replaceChildren();
  const cameras = $('cameraPositions'); cameras.replaceChildren();
  const attitudes = $('aircraftAttitudes'); attitudes.replaceChildren();
  if (!tags.length) {
    emptyRow(attitudes, 5, s.running ? '等待有效的标签姿态' : '暂无有效姿态');
    emptyRow(body, 7, s.running ? (s.deadline_starved ? '暂无满足发布截止时间的结果' : '本帧未检测到 tag36h11') : '暂无有效坐标');
    emptyRow(cameras, 7, s.running ? '等待有效的标签位姿' : '暂无有效相机位置');
  }
  for (const t of tags) {
    const p = t.pose, row = body.insertRow();
    // Older already-open pages/servers may still emit metres during deployment.
    const mm = s.coordinate_unit === 'mm' || p?.unit === 'mm';
    const position = key => p?.[key] == null ? null : p[key] * (mm ? 1 : 1000);
    const values = [t.id,position('x'),position('y'),position('z'),
      p?.distance_mm ?? (p?.distance_m == null ? null : p.distance_m * 1000),p?.reprojection_error_px,t.decision_margin];
    for (const [index, value] of values.entries())
      row.insertCell().textContent = value == null ? '—' : index >= 1 && index <= 4 ? value.toFixed(3) :
        typeof value === 'number' && !Number.isInteger(value) ? value.toFixed(4) : String(value);
    const a = p?.aircraft_attitude, attitudeRow = attitudes.insertRow();
    const attitudeValues = [t.id,a?.roll_deg,a?.pitch_deg,a?.yaw_deg,!a?'姿态不可用':a.euler_singular?'俯仰奇异：Roll/Yaw 不唯一':a.approximate?'未标定 · 估算':'已标定 · 视觉测量'];
    for (const [index,value] of attitudeValues.entries()) attitudeRow.insertCell().textContent = value == null ? '—' : index >= 1 && index <= 3 ? value.toFixed(2) : String(value);
    const camera = p?.camera_in_body, cameraRow = cameras.insertRow();
    const cameraValues = [t.id,camera?.forward_mm,camera?.right_mm,camera?.down_mm,camera?.horizontal_distance_mm,camera?.distance_mm,p?.reprojection_error_px];
    for (const [index,value] of cameraValues.entries()) cameraRow.insertCell().textContent = value == null ? '—' : index === 0 ? String(value) : value.toFixed(index === 6 ? 4 : 3);
  }
  if (s.frame_id != null) {
    const driver = s.driver_to_coordinates_ms;
    const reference=s.capture?.timestamp_reference === 'uvc_host_timestamp_without_hw_refinement' ? 'UVC 主机时间，未做硬件 PTS 校正' : (s.capture?.driver_timestamp_source ?? '不可用');
    workspace.show('coordinateStatus', `帧 ${s.frame_id} · 解码后 ${s.frame_age_ms?.toFixed(2) ?? '—'} ms · 驱动时间戳到坐标 ${driver?.toFixed(2) ?? '不可用'} ms · ${reference}`);
  } else {
    workspace.show('coordinateStatus', s.running ? '等待首个有效坐标帧' : '—');
  }
}

function queueCoordinates(value = latestCoordinates) {
  latestCoordinates = value;
  if (coordinateRenderPending || livePanel.hidden || !value) return;
  coordinateRenderPending = true;
  requestAnimationFrame(() => {
    coordinateRenderPending = false;
    if (!livePanel.hidden) renderCoordinates(latestCoordinates);
  });
}

function renderConnection() {
  if (coordinateStreamLive) workspace.show('streamBadge', '坐标实时推送', 'ok');
  else if (streamOpen) workspace.show('streamBadge', '坐标已连接 · 等待帧', 'pending');
  else if (statusAvailable) workspace.show('streamBadge', '坐标轮询 · 正在重连', 'warning');
  else workspace.show('streamBadge', '坐标连接中断', 'error');
}

const coordinateEvents = new EventSource('/api/coordinates/stream');
coordinateEvents.onopen = () => {
  streamOpen = true;
  renderConnection();
};
coordinateEvents.addEventListener('coordinates', event => {
  try {
    const coordinates = JSON.parse(event.data);
    if (!coordinateStreamLive) {
      coordinateStreamLive = true;
      renderConnection();
    }
    systemLog.update('coordinates', coordinates, event.lastEventId);
    if (!cameraPending && cameraRunning !== coordinates.running) setCameraState(coordinates.running);
    if (!cameraPending) queueCoordinates(coordinates);
  } catch (e) {
    systemLog.error('coordinates', e.message);
  }
});
coordinateEvents.onerror = () => {
  streamOpen = false;
  coordinateStreamLive = false;
  systemLog.error('coordinates', '坐标推送连接中断');
  renderConnection();
  if (statusAvailable) queueCoordinates(lastStatus);
  else clearConnection();
};

function clearConnection() {
  setCameraState(null);
  queueCoordinates({running:false, message:'与板卡的连接中断，正在重试。'});
}

function previewIndicator(s = lastStatus) {
  if (!$('previewEnabled').checked || !cameraRunning || livePanel.hidden || !s) {
    workspace.show('previewStatus', '');
    return;
  }
  if (previewFailed) {
    workspace.show('previewStatus', '预览连接失败，可关闭后重新开启。', 'error');
    return;
  }
  if (!previewImageReady) {
    workspace.show('previewStatus', '正在等待首帧…', 'pending');
    return;
  }
  const detection = s.preview_tag_count == null ? '等待检测标注' : `本预览帧检出 ${s.preview_tag_count} 个目标`;
  workspace.show('previewStatus', `${detection} · 标注帧龄 ${s.preview_detection_age_ms?.toFixed(1) ?? '—'} ms`);
}

function updatePreview() {
  const requested = $('previewEnabled').checked;
  const enabled = requested && cameraRunning && !livePanel.hidden;
  if (enabled && !feed.hasAttribute('src')) {
    previewFailed = false;
    feed.src = '/video_feed';
  } else if (!enabled && feed.hasAttribute('src')) {
    feed.removeAttribute('src');
    previewImageReady = previewFailed = false;
    video.style.aspectRatio = '';
  }
  feed.hidden = !enabled || !previewImageReady;
  video.classList.toggle('is-idle', !enabled || previewFailed);
  $('empty').hidden = !feed.hidden;
  workspace.show('empty', !requested ? '视频预览已关闭' : cameraRunning === null ? '相机状态未知' :
    !cameraRunning ? '相机未运行' : previewFailed ? '视频预览连接失败' : '正在连接视频预览…');
  previewIndicator();
}

feed.addEventListener('load', () => {
  if (!feed.hasAttribute('src') || !feed.naturalWidth || previewImageReady) return;
  previewImageReady = true;
  video.style.aspectRatio = `${feed.naturalWidth} / ${feed.naturalHeight}`;
  updatePreview();
});
feed.addEventListener('error', () => {
  if (!feed.hasAttribute('src') || livePanel.hidden) return;
  previewFailed = true;
  previewImageReady = false;
  updatePreview();
});
$('previewEnabled').addEventListener('change', updatePreview);
document.addEventListener('workspacechange', () => {
  updatePreview();
  queueCoordinates();
});

async function poll() {
  const revision = cameraRevision;
  try {
    const r = await fetch('/api/status', {cache:'no-store', signal:AbortSignal.timeout(2500)}); if (!r.ok) throw Error('服务不可用');
    const s = await r.json();
    systemLog.update('status', s);
    configuration.load(s.config);
    if (revision !== cameraRevision || cameraPending) return;
    statusAvailable = true;
    lastStatus = s;
    renderConnection();
    setCameraState(s.running);
    if (!coordinateStreamLive || s.deadline_starved || !s.running) queueCoordinates(s);
    workspace.show('fps', s.running && Number.isFinite(s.fps) ? s.fps.toFixed(1) + ' FPS' : '—');
    workspace.show('resolution', s.running && s.resolution ? s.resolution.join(' × ') : '—');
    workspace.show('accuracy', s.config.calibrated ? '使用已标定内参' : '未标定 · 估算坐标',
      s.config.calibrated ? '' : 'warning');
    const ms = value => value == null ? '—' : value.toFixed(3);
    $('timings').textContent = `输入 ${s.capture_format ?? '—'} / ${s.capture_fps?.toFixed(1) ?? '—'} FPS · 检测 ${ms(s.detector_ms)} ms · 位姿 ${ms(s.pose_ms)} ms · ${s.scan_mode ?? 'full'} / ${s.roi_skip_reason ?? '—'} · 搜索面积 ${((s.roi_area_ratio ?? 1)*100).toFixed(0)}% · 后台全图 ${s.runtime?.background_discovery ? ms(s.discovery_ms)+' ms（独立线程）' : '关闭'} · 绘制 ${ms(s.draw_ms ?? 0)} ms · 编码 ${ms(s.encode_ms ?? 0)} ms`;
    const pipeline=s.detection_pipeline || {};
    const parallelStats=$('parallelStats'); if(parallelStats) parallelStats.textContent = `并行 ${pipeline.workers ?? s.config?.detection_workers ?? '—'} 路 · 内部 ${s.runtime?.lane_threads?.join('+') ?? '—'} 线程 · 截止 ${pipeline.timeout_ms ?? s.config?.detection_timeout_ms ?? '—'} ms · 已发布 ${pipeline.published ?? 0} · 超时丢弃 ${(pipeline.expired_jobs ?? 0)+(pipeline.expired_pending ?? 0)+(pipeline.expired_before_publish ?? 0)} · 等待帧覆盖 ${pipeline.pending_replaced ?? 0} · 迟到结果 ${pipeline.late_results ?? 0} · 发布越限 ${pipeline.publication_deadline_overruns ?? 0}`;
    previewIndicator(s);
    const timing=s.capture_timing || {}, controls=s.camera_controls || {};
    const exposure=controls.exposure_value_is_manual ? `${controls.requested_exposure_us ?? controls.exposure_absolute_100us * 100} μs（请求；V4L2 档位 ${controls.exposure_absolute_100us} × 100 μs）` : '自动/保持（自动曝光实际值未测量）';
    $('captureTiming').textContent = `驱动时间戳→取到压缩帧 ${ms(timing.driver_to_dequeue_ms)} ms · 解码 ${ms(timing.decode_ms)} ms · 到达间隔 ${ms(timing.arrival_interval_ms)} ms · 图像 ${((timing.encoded_bytes || 0)/1024).toFixed(1)} KiB · 曝光 ${exposure} · 动态帧率 ${controls.dynamic_framerate == null ? '不可用' : controls.dynamic_framerate ? '允许' : '关闭'}（控制值为启动时读取）`;
  } catch (e) {
    systemLog.error('status', e.message);
    if (revision !== cameraRevision || cameraPending) return;
    statusAvailable = false;
    renderConnection();
    workspace.show('fps', '—');
    workspace.show('resolution', '—');
    if (!coordinateStreamLive) clearConnection();
  } finally { setTimeout(poll, 1000); }
}
for (const action of ['start', 'stop']) {
  const button = $(action), starting = action === 'start';
  button.onclick = async () => {
    cameraPending = true;
    cameraRevision++;
    updateCameraButtons();
    workspace.busy(button, true);
    workspace.show('cameraFeedback', starting ? '正在启动相机…' : '正在停止相机…', 'pending');
    try {
      await post('/api/camera/' + action);
      setCameraState(starting);
      if (!starting) queueCoordinates({running:false});
      workspace.show('cameraFeedback', starting ? '相机已启动。' : '相机已停止。', 'ok');
    } catch (error) {
      workspace.show('cameraFeedback', error.message, 'error');
    } finally {
      cameraPending = false;
      workspace.busy(button, false);
      updateCameraButtons();
    }
  };
}
updatePreview(); poll();
const diagnosticsPanel = $('panel-diagnostics');
let runtimeTimer, runtimePending = false;
const cpuPercent = value => Number.isFinite(value) ? value.toFixed(1) + '%' : '—';
const temperatureLabels = {cpub_thermal_zone:'CPU 大核', cpul_thermal_zone:'CPU 小核',
  ddr_thermal_zone:'DDR', npu_thermal_zone:'NPU', gpu_thermal_zone:'GPU', skin_zone:'表面'};

function boardCoreRoles(config, active) {
  const roles = new Map();
  if (!config?.bind_cores) return roles;
  function add(cpus, label) {
    for (const cpu of new Set(cpus.filter(Number.isInteger))) {
      roles.set(cpu, [...(roles.get(cpu) || []), label]);
    }
  }
  add(config.web_cpus || [], 'Web 服务');
  add([config.publish_cpu], '坐标发布');
  add([config.preview_cpu], '视频预览');
  add([config.capture_cpu], '相机采集与解码');
  add([config.control_cpu], 'MAVLink 与位置闭环');
  add(active?.lane_cpus?.length > 1 ? active.lane_cpus.flat()
    : [config.detect_cpu, ...(config.worker_cpus || [])], '前台 Tag 检测');
  if (config.background_discovery && config.roi_enabled) {
    add([config.discovery_cpu, ...(config.discovery_worker_cpus || [])], '后台全图搜索');
  }
  return roles;
}

function boardThreadTask(thread, isEngine, frontWorkers, backgroundWorkers) {
  if (!isEngine) return 'Web 服务';
  if (backgroundWorkers.has(thread.tid) || thread.name === 'apt-discover') return '后台全图搜索';
  if (frontWorkers.has(thread.tid) || /^apt-detect\d+$/.test(thread.name)) return '前台 Tag 检测';
  return {'apt-capture':'相机采集与解码', 'apt-publish':'坐标发布',
    'apt-preview':'视频预览', 'apt-mavlink':'MAVLink 与位置闭环'}[thread.name] || '引擎其他线程';
}

function renderBoardPerformance(runtime) {
  const temps = runtime.temperatures || [], cores = runtime.cores || [];
  $('boardTemperatures').textContent = temps.length
    ? '温度 · ' + temps.map(t => `${temperatureLabels[t.name] || t.name} ${t.celsius.toFixed(1)} °C`).join(' · ')
    : '温度传感器数据不可用';
  const interval = runtime.sample_interval_s;
  $('boardCores').textContent = cores.length
    ? interval > 0
      ? `CPU 采样区间 · 近 ${interval.toFixed(1)} 秒`
      : '正在采集 CPU 占用率…'
    : '核心占用率不可用';
  const config = statusAvailable ? lastStatus?.config : null;
  const engine = statusAvailable && lastStatus?.running &&
    lastStatus.runtime?.engine_pid === runtime.engine_pid ? lastStatus.runtime : null;
  const roles = boardCoreRoles(config, engine);
  const frontWorkers = new Set(engine?.worker_tids);
  const backgroundWorkers = new Set(engine?.discovery_worker_tids);
  const taskLoad = new Map(), pinnedLoad = new Map();
  const threads = [...(runtime.threads || [])].sort((a,b) =>
    (b.cpu_percent ?? -1) - (a.cpu_percent ?? -1) || a.tid - b.tid);
  const body = $('boardThreads');
  body.replaceChildren();
  if (!threads.length) {
    const cell = body.insertRow().insertCell();
    cell.colSpan = 7;
    cell.textContent = '线程数据不可用';
  }
  for (const thread of threads) {
    const row = body.insertRow();
    const isEngine = thread.pid === runtime.engine_pid;
    const task = boardThreadTask(thread, isEngine, frontWorkers, backgroundWorkers);
    const usage = thread.cpu_percent;
    if (Number.isFinite(usage)) {
      taskLoad.set(task, (taskLoad.get(task) || 0) + usage);
      if (/^\d+$/.test(thread.cpus)) {
        const cpu = Number(thread.cpus);
        pinnedLoad.set(cpu, (pinnedLoad.get(cpu) || 0) + usage);
      }
    }
    for (const value of [isEngine ? '引擎' : 'Web', task, thread.name, thread.tid, cpuPercent(usage),
      thread.last_cpu ?? '—', thread.cpus || '—']) row.insertCell().textContent = value;
  }
  const busiest = [...taskLoad].filter(([, usage]) => usage > 0).sort((a,b) => b[1] - a[1]).slice(0,3);
  $('boardTaskLoad').textContent = busiest.length
    ? '最忙任务 · ' + busiest.map(([task, usage]) => `${task} ${cpuPercent(usage)}`).join(' · ')
    : taskLoad.size ? '本次采样未记录到服务线程负载' : '等待线程负载样本…';
  const coreRows = $('boardCoreRows');
  coreRows.replaceChildren();
  if (!cores.length) {
    const cell = coreRows.insertRow().insertCell();
    cell.colSpan = 4;
    cell.textContent = '核心数据不可用';
  }
  for (const core of cores) {
    const row = coreRows.insertRow();
    const label = roles.get(core.cpu)?.join(' / ') ??
      (config ? (config.bind_cores ? '未分配 AprilTag 专用任务' : '未启用绑核') : '等待绑核配置');
    for (const value of [`CPU ${core.cpu}`, label, cpuPercent(core.cpu_percent),
      cpuPercent(pinnedLoad.get(core.cpu))]) row.insertCell().textContent = value;
  }
}
async function runtimePoll() {
  if (runtimePending) return;
  runtimePending = true;
  try {
    const response = await fetch('/api/runtime', {cache:'no-store', signal:AbortSignal.timeout(3000)});
    if (!response.ok) throw Error('运行信息不可用');
    const runtime = await response.json();
    systemLog.update('runtime', runtime);
    $('runtime').textContent = `C++ 引擎 PID ${runtime.engine_pid} · Web PID ${runtime.web_pid} · `+
      runtime.frequency.map(p => `${p.policy} ${Number(p.scaling_cur_freq)/1000} MHz（请求 ${Number(p.scaling_min_freq)/1000}–${Number(p.scaling_max_freq)/1000}）`).join(' · ');
    renderBoardPerformance(runtime);
  } catch (error) {
    systemLog.error('runtime', error.message);
    $('runtime').textContent = '运行信息暂时不可用，正在重试。';
    renderBoardPerformance({});
  } finally {
    runtimePending = false;
    runtimeTimer = setTimeout(runtimePoll, diagnosticsPanel.hidden ? 10000 : 1000);
  }
}
document.addEventListener('workspacechange', () => {
  if (diagnosticsPanel.hidden) return;
  clearTimeout(runtimeTimer);
  runtimePoll();
});
runtimePoll();

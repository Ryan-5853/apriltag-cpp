const $ = id => document.getElementById(id), form = $('settings');
let loaded = false, coordinateStreamLive = false;
async function post(url, data) {
  systemLog.event('command', {path:url, event:'request'});
  try {
    const r = await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(data || {})});
    const j = await r.json(); if (!r.ok) throw Error(j.error || '操作失败');
    systemLog.event('command', {path:url, event:'success', response:j});
    return j;
  } catch (e) {
    systemLog.event('command', {path:url, event:'error', error:e.message});
    throw e;
  }
}
function fill(c) {
  if (c.landing) fillLanding(c.landing);
  if (c.bind_cores != null) form.elements.detector_threads.max = c.bind_cores ? c.worker_cpus.length : 8;
  for (const [key, value] of Object.entries(c)) {
    if (key === 'tag_size_m') { form.elements.tag_size_mm.value = value * 1000; continue; }
    const e = form.elements.namedItem(key); if (!e) continue;
    if (e.type === 'checkbox') e.checked = value;
    else e.value = Array.isArray(value) ? value.join(', ') : value;
  }
}
function renderCoordinates(s) {
  $('badge').textContent = s.running ? '● 摄像头在线' : '○ 摄像头离线';
  $('badge').className = 'badge'+(s.running ? ' online' : '');
  $('message').textContent = s.message;
  const tags = s.running ? s.tags : [];
  $('count').textContent = s.deadline_starved ? '— TAGS' : tags.length+' TAGS';
  const body = $('tags'); body.replaceChildren();
  const cameras = $('cameraPositions'); cameras.replaceChildren();
  const attitudes = $('aircraftAttitudes'); attitudes.replaceChildren();
  if (!tags.length) { const td = attitudes.insertRow().insertCell(); td.colSpan = 5; td.textContent = s.running ? '等待有效的底部标签姿态' : '摄像头离线，姿态已失效'; }
  if (!tags.length) { const td = body.insertRow().insertCell(); td.colSpan = 7; td.textContent = s.running ? (s.deadline_starved ? '暂无满足坐标发布截止时间的结果' : '本帧未检测到 tag36h11') : '摄像头离线，坐标已失效'; }
  if (!tags.length) { const td = cameras.insertRow().insertCell(); td.colSpan = 7; td.textContent = s.running ? (s.deadline_starved ? '等待有效坐标，预览检测结果单独显示' : '等待目标板位姿') : '摄像头离线，位置已失效'; }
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
    $('coordinateStatus').textContent = `${coordinateStreamLive ? '坐标逐帧推送' : '状态轮询'} · 帧 ${s.frame_id} · 解码后 ${s.frame_age_ms?.toFixed(2) ?? '—'} ms · 驱动时间戳到坐标 ${driver?.toFixed(2) ?? '不可用'} ms · 时间戳 ${reference}`;
  }
}
const coordinateEvents = new EventSource('/api/coordinates/stream');
coordinateEvents.addEventListener('coordinates', event => {
  try {
    const coordinates = JSON.parse(event.data);
    coordinateStreamLive = true;
    systemLog.update('coordinates', coordinates, event.lastEventId);
    renderCoordinates(coordinates);
  } catch (e) {
    systemLog.error('coordinates', e.message);
    $('coordinateStatus').textContent = '坐标事件解析失败：'+e.message;
  }
});
coordinateEvents.onerror = () => {
  coordinateStreamLive = false;
  systemLog.error('coordinates', '坐标推送连接中断');
  $('coordinateStatus').textContent = '坐标推送重连中，暂用状态轮询';
  $('tags').textContent = '连接中断，等待新坐标';
  $('cameraPositions').textContent = '连接中断，相机位置待更新';
  $('aircraftAttitudes').textContent = '连接中断，姿态已失效';
};
function updatePreview() {
  const enabled = $('previewEnabled').checked;
  if (enabled) $('feed').src = '/video_feed';
  else { $('feed').removeAttribute('src'); $('feed').classList.add('hidden'); $('empty').textContent = '视频预览已关闭，坐标检测持续运行'; }
}
$('previewEnabled').onchange = updatePreview;
async function poll() {
  try {
    const r = await fetch('/api/status', {cache:'no-store'}); if (!r.ok) throw Error('服务不可用');
    const s = await r.json();
    systemLog.update('status', s);
    if (!loaded) { fill(s.config); loaded = true; }
    if (!coordinateStreamLive || s.deadline_starved) renderCoordinates(s);
    $('fps').textContent = s.fps+' FPS';
    $('resolution').textContent = s.resolution ? s.resolution.join(' × ') : '—';
    $('feed').classList.toggle('hidden', !s.running || !$('previewEnabled').checked);
    $('empty').textContent = $('previewEnabled').checked ? s.message : '视频预览已关闭，坐标检测持续运行';
    $('accuracy').textContent = s.config.calibrated ? '已输入标定参数' : '未标定 · 估算坐标，仅供预览';
    const ms = value => value == null ? '—' : value.toFixed(3);
    $('timings').textContent = `输入 ${s.capture_format ?? '—'} / ${s.capture_fps?.toFixed(1) ?? '—'} FPS · 检测 ${ms(s.detector_ms)} ms · 位姿 ${ms(s.pose_ms)} ms · ${s.scan_mode ?? 'full'} / ${s.roi_skip_reason ?? '—'} · 搜索面积 ${((s.roi_area_ratio ?? 1)*100).toFixed(0)}% · 后台全图 ${s.runtime?.background_discovery ? ms(s.discovery_ms)+' ms（独立线程）' : '关闭'} · 绘制 ${ms(s.draw_ms ?? 0)} ms · 编码 ${ms(s.encode_ms ?? 0)} ms`;
    const pipeline=s.detection_pipeline || {};
    const parallelStats=$('parallelStats'); if(parallelStats) parallelStats.textContent = `并行 ${pipeline.workers ?? s.config?.detection_workers ?? '—'} 路 · 内部 ${s.runtime?.lane_threads?.join('+') ?? '—'} 线程 · 截止 ${pipeline.timeout_ms ?? s.config?.detection_timeout_ms ?? '—'} ms · 已发布 ${pipeline.published ?? 0} · 超时丢弃 ${(pipeline.expired_jobs ?? 0)+(pipeline.expired_pending ?? 0)+(pipeline.expired_before_publish ?? 0)} · 等待帧覆盖 ${pipeline.pending_replaced ?? 0} · 迟到结果 ${pipeline.late_results ?? 0} · 发布越限 ${pipeline.publication_deadline_overruns ?? 0}`;
    const previewStatus=$('previewStatus'); if(previewStatus) { const mode=!$('previewEnabled').checked ? '已关闭' : s.preview_tag_count == null ? '实时画面 · 等待检测结果（不表示未检出）' : s.preview_tag_count ? `已检出 ${s.preview_tag_count} 个目标` : '本帧已检测 · 未检出目标'; previewStatus.textContent = `预览：${mode} · 标注窗口 ${s.config.preview_overlay_timeout_ms ?? 100} ms · 标注帧龄（选帧时）${s.preview_detection_age_ms == null ? '—' : s.preview_detection_age_ms.toFixed(1)} ms`; }
    const timing=s.capture_timing || {}, controls=s.camera_controls || {};
    const exposure=controls.exposure_value_is_manual ? `${controls.exposure_absolute_100us/10} ms（手动）` : '自动/保持（自动曝光实际值未测量）';
    $('captureTiming').textContent = `驱动时间戳→取到压缩帧 ${ms(timing.driver_to_dequeue_ms)} ms · 解码 ${ms(timing.decode_ms)} ms · 到达间隔 ${ms(timing.arrival_interval_ms)} ms · 图像 ${((timing.encoded_bytes || 0)/1024).toFixed(1)} KiB · 曝光 ${exposure} · 动态帧率 ${controls.dynamic_framerate == null ? '不可用' : controls.dynamic_framerate ? '允许' : '关闭'}（控制值为启动时读取）`;
  } catch (e) {
    systemLog.error('status', e.message);
    $('message').textContent = e.message;
    if (!coordinateStreamLive) { $('badge').textContent = '服务断开'; $('tags').textContent = '连接断开，坐标已失效'; $('cameraPositions').textContent = '连接断开，相机位置已失效'; $('aircraftAttitudes').textContent = '连接断开，姿态已失效'; }
  } finally { setTimeout(poll, 1000); }
}
form.addEventListener('submit', async e => {
  e.preventDefault(); const button = form.querySelector('button'); button.disabled = true;
  try {
    const c = {};
    for (const key of ['camera_index','width','height','fps','fx','fy','cx','cy','quad_decimate','detector_threads','detection_workers','detection_timeout_ms','jpeg_quality','preview_fps','preview_overlay_timeout_ms','roi_full_scan_interval']) c[key] = Number(form.elements.namedItem(key).value);
    c.tag_size_m = Number(form.elements.tag_size_mm.value) / 1000;
    c.capture_format = form.elements.capture_format.value; c.calibrated = form.elements.calibrated.checked;
    c.roi_enabled = form.elements.roi_enabled.checked; c.distortion = form.elements.distortion.value.split(',').map(v => Number(v.trim()));
    c.background_discovery = form.elements.background_discovery.checked;
    c.exposure_mode = form.elements.exposure_mode.value;
    c.exposure_ms = Number(form.elements.exposure_ms.value);
    c.exposure_dynamic_framerate = form.elements.exposure_dynamic_framerate.value;
    c.landing = readLanding();
    await post('/api/config', c); $('formMessage').textContent = '已保存，正在连接摄像头';
  } catch (e) { $('formMessage').textContent = e.message; }
  finally { button.disabled = false; }
});
for (const action of ['start','stop']) $(action).onclick = async () => {
  try { await post('/api/camera/'+action); } catch (e) { $('message').textContent = e.message; }
};
$('calibration').onchange = async e => {
  try {
    const c = JSON.parse(await e.target.files[0].text());
    for (const key of ['width','height','fx','fy','cx','cy','distortion']) if (!(key in c)) throw Error('标定文件缺少 '+key);
    fill(c); form.elements.calibrated.checked = true; $('formMessage').textContent = '已载入内参，请点击保存并重新连接';
  } catch (e) { $('formMessage').textContent = '导入失败：'+e.message; }
};
updatePreview(); poll();
async function runtimePoll() {
  try {
    const response = await fetch('/api/runtime', {cache:'no-store'});
    if (!response.ok) throw Error('运行信息不可用');
    const runtime = await response.json();
    systemLog.update('runtime', runtime);
    $('runtime').textContent = `C++ 引擎 PID ${runtime.engine_pid} · Web PID ${runtime.web_pid} · `+
      runtime.frequency.map(p => `${p.policy} ${Number(p.scaling_cur_freq)/1000} MHz（请求 ${Number(p.scaling_min_freq)/1000}–${Number(p.scaling_max_freq)/1000}）`).join(' · ');
  } catch (error) { systemLog.error('runtime', error.message); $('runtime').textContent = error.message; }
  finally { setTimeout(runtimePoll, 10000); }
}
runtimePoll();

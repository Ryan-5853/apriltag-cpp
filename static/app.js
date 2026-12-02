const $ = id => document.getElementById(id), form = $('settings');
let loaded = false, coordinateStreamLive = false;
async function post(url, data) {
  const r = await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(data || {})});
  const j = await r.json(); if (!r.ok) throw Error(j.error || '操作失败'); return j;
}
function fill(c) {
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
  $('count').textContent = tags.length+' TAGS';
  const body = $('tags'); body.replaceChildren();
  if (!tags.length) { const td = body.insertRow().insertCell(); td.colSpan = 7; td.textContent = s.running ? '未检测到 tag36h11' : '摄像头离线，坐标已失效'; }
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
  }
  if (s.frame_id != null) {
    const driver = s.driver_to_coordinates_ms;
    $('coordinateStatus').textContent = `${coordinateStreamLive ? '坐标逐帧推送' : '状态轮询'} · 帧 ${s.frame_id} · 解码后 ${s.frame_age_ms?.toFixed(2) ?? '—'} ms · 驱动时间戳到坐标 ${driver?.toFixed(2) ?? '不可用'} ms · 时间戳 ${s.capture?.driver_timestamp_source ?? '不可用'}`;
  }
}
const coordinateEvents = new EventSource('/api/coordinates/stream');
coordinateEvents.addEventListener('coordinates', event => {
  try { coordinateStreamLive = true; renderCoordinates(JSON.parse(event.data)); }
  catch (e) { $('coordinateStatus').textContent = '坐标事件解析失败：'+e.message; }
});
coordinateEvents.onerror = () => {
  coordinateStreamLive = false;
  $('coordinateStatus').textContent = '坐标推送重连中，暂用状态轮询';
  $('tags').textContent = '连接中断，等待新坐标';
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
    const s = await r.json(); if (!loaded) { fill(s.config); loaded = true; }
    if (!coordinateStreamLive) renderCoordinates(s);
    $('fps').textContent = s.fps+' FPS';
    $('resolution').textContent = s.resolution ? s.resolution.join(' × ') : '—';
    $('feed').classList.toggle('hidden', !s.running || !$('previewEnabled').checked);
    $('empty').textContent = $('previewEnabled').checked ? s.message : '视频预览已关闭，坐标检测持续运行';
    $('accuracy').textContent = s.config.calibrated ? '已输入标定参数' : '未标定 · 估算坐标，仅供预览';
    $('timings').textContent = `输入 ${s.capture_format ?? '—'} / ${s.capture_fps?.toFixed(1) ?? '—'} FPS · 灰度 ${s.gray_ms ?? '—'} ms · 检测 ${s.detector_ms ?? '—'} ms · 位姿 ${s.pose_ms ?? '—'} ms · ${s.scan_mode ?? 'full'} / ${s.roi_skip_reason ?? '—'} · 搜索面积 ${((s.roi_area_ratio ?? 1)*100).toFixed(0)}% · 绘制 ${s.draw_ms ?? 0} ms · 编码 ${s.encode_ms ?? 0} ms`;
  } catch (e) {
    $('message').textContent = e.message;
    if (!coordinateStreamLive) { $('badge').textContent = '服务断开'; $('tags').textContent = '连接断开，坐标已失效'; }
  } finally { setTimeout(poll, 1000); }
}
form.addEventListener('submit', async e => {
  e.preventDefault(); const button = form.querySelector('button'); button.disabled = true;
  try {
    const c = {};
    for (const key of ['camera_index','width','height','fps','fx','fy','cx','cy','quad_decimate','detector_threads','jpeg_quality','preview_fps','roi_full_scan_interval']) c[key] = Number(form.elements.namedItem(key).value);
    c.tag_size_m = Number(form.elements.tag_size_mm.value) / 1000;
    c.capture_format = form.elements.capture_format.value; c.calibrated = form.elements.calibrated.checked;
    c.roi_enabled = form.elements.roi_enabled.checked; c.distortion = form.elements.distortion.value.split(',').map(v => Number(v.trim()));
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

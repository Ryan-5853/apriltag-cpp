(() => {
  const byId = id => document.getElementById(id);
  const post = byId('postForm');
  let postDirty = false;
  const form = byId('armForm');
  const canvas = byId('armCanvas');
  const ctx = canvas.getContext('2d');
  const slider = byId('armHeight');
  const follow = byId('armFollowHeight');
  const file = byId('armFile');
  let state, busy = false, dirty = false, sliceRequest = null;
  let graspFeedback = '';
  let slices = new Map();

  const text = (id, value) => { byId(id).textContent = value; };
  const number = (value, digits = 1) => Number.isFinite(value) ? value.toFixed(digits) : '—';
  const vector = (value, digits = 1) => Array.isArray(value) ? value.map(v => number(v, digits)).join(' / ') : '—';
  const milliseconds = value => Number.isFinite(value) ? value.toFixed(2) + ' ms' : '—';
  const overviewVisible = () => !document.hidden && !byId('panel-overview').hidden;

  async function request(path, options) {
    const response = await fetch('/api/arm' + path, {cache: 'no-store', ...options});
    const data = await response.json();
    if (!response.ok || data.error) throw new Error(data.error || '请求失败');
    return data;
  }

  function actions() {
    post.querySelector('fieldset').disabled = busy || !state || state.enabled;
    for (const axis of ['u','v','h']) post.elements['post_'+axis+'_mm'].disabled = post.elements.post_custom.value !== '1';
    const wantedPort = form.elements.serial_device.value;
    const configuredPort = state?.config?.serial_device;
    const available = state?.serial_ports?.includes(configuredPort);
    form.querySelector('fieldset').disabled = busy || !state || state.enabled;
    byId('armStart').disabled = busy || dirty || postDirty || !state?.level_available || !available || state.enabled || wantedPort !== configuredPort;
    byId('armStop').disabled = busy || !state?.enabled;
    byId('armGrasp').disabled = busy || !state?.gripper_ready || !state.exact_reachable || !state.yaw_ok || state.grabbing || state.close_confirmed;
    byId('armRelease').disabled = busy || !state?.gripper_release_ready;
    const grip=state?.grip;
    const graspStatus = (state?.gripper_error || (grip?.cycle ? grip.message : graspFeedback || graspAvailability())) +
      (grip?.log_error?' · 抓取日志写入异常':'');
    if (byId('armGraspFeedback').textContent !== graspStatus) text('armGraspFeedback', graspStatus);
    byId('armImport').disabled = busy || !state || state.enabled || !file.files.length;
    byId('armClear').disabled = busy || !state || state.enabled || !(state.workspace || state.import_error);
  }

  function graspAvailability() {
    if (!state) return '等待读取夹爪状态';
    if (state.emergency || state.post_state) return '跟踪已锁定，下一轮请先停止发送';
    if (state.gripper_ready && state.gripper_release_ready) return '';
    if (state.serial_error) return state.serial_error;
    if (!state.workspace) return '请先导入机械臂工作流';
    if (!state.enabled) return '请先开始追踪并完成串口核对';
    if (!state.serial_verified) return '正在核对舵机串口';
    return state.gripper_release_ready ? '当前工作流缺少夹爪零位' : '当前工作流缺少夹爪松开位置';
  }

  function redraw() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const ws = state?.workspace;
    if (!ws) return;
    const [cols, rows] = ws.size;
    const [lowU, lowV] = ws.low_uv_mm;
    const ratio = Math.min((canvas.width - 138) / cols, (canvas.height - 70) / rows);
    const width = cols * ratio, height = rows * ratio;
    const x0 = (canvas.width - width) / 2;
    const y0 = (canvas.height - height) / 2 - 5;
    const x = u => x0 + (u - lowU) * ratio / ws.step_mm;
    const y = v => y0 + height - (v - lowV) * ratio / ws.step_mm;
    ctx.fillStyle = '#152823';
    ctx.fillRect(x0, y0, width, height);
    const slice = slices.get(Number(slider.value));
    if (slice?.key === ws.key) {
      ctx.fillStyle = '#367bb7';
      for (let row = 0; row < rows; row++) for (let col = 0; col < cols; col++) {
        if (slice.mask[row * cols + col] === '1')
          ctx.fillRect(x0 + col * ratio, y0 + (rows - row - 1) * ratio, ratio + .2, ratio + .2);
      }
    }
    ctx.strokeStyle = '#536c65';
    ctx.strokeRect(x0, y0, width, height);
    ctx.font = '13px system-ui';
    ctx.fillStyle = '#a6c4bb';
    ctx.textAlign = 'center';
    for (const t of [0, .5, 1]) {
      ctx.fillText(number(lowU + t * cols * ws.step_mm, 0), x0 + t * width, y0 + height + 18);
    }
    ctx.fillText('U / mm', x0 + width / 2, y0 + height + 35);
    ctx.textAlign = 'right';
    for (const t of [0, .5, 1]) {
      ctx.fillText(number(lowV + t * rows * ws.step_mm, 0), x0 - 7, y0 + (1 - t) * height + 4);
    }
    ctx.fillText('V / mm', x0 - 7, y0 - 9);
    const target = state.target_uvh_mm;
    if (!target?.every(Number.isFinite)) return;
    const targetX = x(target[0]), targetY = y(target[1]);
    const px = Math.max(x0, Math.min(x0 + width, targetX));
    const py = Math.max(y0, Math.min(y0 + height, targetY));
    ctx.beginPath();
    ctx.fillStyle = state.in_range ? '#67f0aa' : '#ffb45d';
    if (px === targetX && py === targetY) {
      ctx.arc(px, py, 6, 0, 2 * Math.PI);
    } else {
      const direction = Math.atan2(targetY - py, targetX - px);
      ctx.moveTo(px + Math.cos(direction) * 9, py + Math.sin(direction) * 9);
      ctx.lineTo(px + Math.cos(direction + 2.4) * 8, py + Math.sin(direction + 2.4) * 8);
      ctx.lineTo(px + Math.cos(direction - 2.4) * 8, py + Math.sin(direction - 2.4) * 8);
      ctx.closePath();
    }
    ctx.fill();
    if (slice && Math.abs(target[2] - slice.height_mm) > (ws.heights_mm[1] - ws.heights_mm[0]) / 48) {
      ctx.textAlign = 'left';
      ctx.fillText('目标高度 ' + number(target[2]) + ' mm', 12, 20);
    }
  }

  async function updateSlice() {
    const ws = state?.workspace;
    if (!ws) return;
    const index = Number(slider.value);
    const height = ws.heights_mm[0] + (ws.heights_mm[1] - ws.heights_mm[0]) * index / 48;
    text('armHeightText', 'H ' + number(height) + ' mm');
    if (slices.has(index) || sliceRequest) return;
    sliceRequest = request('/slice/' + index, {signal: AbortSignal.timeout(2500)});
    try {
      const slice = await sliceRequest;
      if (slice.key === state?.workspace?.key) slices.set(slice.index, slice);
      redraw();
    } catch (error) {
      if (!busy) text('armFeedback', '切片读取失败 · ' + error.message);
    } finally { sliceRequest = null; }
  }

  function render(data) {
    const previous = state;
    state = data;
    const ws = data.workspace;
    if (previous?.workspace?.key !== ws?.key) slices = new Map();
    byId('armEmpty').hidden = Boolean(ws);
    slider.disabled = !ws || follow.checked;
    const badge = byId('armBadge');
    badge.textContent = data.enabled ? (data.home_commanded ? (data.home_reached || data.home_target_sent ? '等待目标' : '回原点') :
      data.serial_verified ? '追踪已启用' : '核对舵机中') :
      (data.serial_error ? '串口异常' : data.in_range === true ? '可查表 · 待机' :
        data.in_range === false ? '超出查表范围' : '追踪关闭');
    badge.dataset.tone = data.serial_error || data.in_range === false ? 'error' :
      (data.in_range ? 'ok' : 'pending');
    byId('armAbortBar').hidden = !data.enabled;
    const phase = {recovery:data.message,extending:'锁定伸出',holding:'停留中',returning:'水平回程',done:'回程指令已发送'};
    if (data.emergency || data.post_state || data.height_blocked)
      badge.textContent = data.emergency ? '急停锁定' : data.height_blocked ? (data.enabled ? '高度保护 · 回原点' : '高度限制') : phase[data.post_state];
    text('abortStatus', data.emergency ? data.message + (data.gripper_error || '') : data.post_state ? phase[data.post_state] : '');
    text('armMinHeight', data.config.min_height_mm);
    text('armMaxHeight', data.config.max_height_mm);
    post.elements.post_h_mm.min = data.config.min_height_mm;
    if (!postDirty) for (const field of post.querySelectorAll('[name]')) field.value = data.config[field.name];
    if (data.enabled) text('postFeedback', '停止发送后可修改参数。');
    else if (previous?.enabled) text('postFeedback', '');
    text('armState', data.message + (data.remaining_ms ? ' · '+data.remaining_ms+' ms' : ''));
    const mode = data.close_confirmed ? '已下发收紧' : data.grabbing ? '抓取中' :
      data.auto_grasp_guard_waiting ? '自动 · 等待首次跟随' :
      data.auto_grasp_guard_remaining_ms > 0 ? '启动保护剩余 ' + data.auto_grasp_guard_remaining_ms + ' ms' :
      data.auto_armed ? '自动待命' : data.config.auto_grasp ? (data.enabled ? '自动 · 暂停' : '自动 · 未启动') : '手动';
    text('armYaw', vector([data.arm_yaw_deg, data.aircraft_yaw_deg]));
    text('armYawError', Number.isFinite(data.yaw_error_deg)
      ? number(data.yaw_error_deg, 2) + ' / ±' + data.config.yaw_tolerance_deg + ' · ' + (data.yaw_ok ? '达标' : '超限')
      : '— · 等待有效位姿');
    text('armMode', mode + ' / ' + (data.stable_ms ?? 0) + ' ms');
    text('armXY', Array.isArray(data.xy_error_mm)
      ? vector(data.xy_error_mm) + ' · ±' + data.config.xy_tolerance_mm + ' · ' + (data.xy_ok ? '达标' : '超限')
      : '—');
    text('armVelocity', [data.horizontal_mm_s, data.vertical_mm_s].map(v => number(v)).join(' / '));
    if (data.close_confirmed) graspFeedback = '夹爪收紧指令已确认，实际抓取结果请现场确认';
    else if (!busy && graspFeedback.startsWith('夹爪收紧指令已确认')) graspFeedback = '';
    text('armHomeHint', !ws ? '导入包含关节原点的工作流后可自动收回。' :
      data.level_available ? '开始跟踪会直接驱动五轴回原点，夹爪保持不变。请先确认路径无障碍，五轴到位后才跟踪。' :
      data.home_available ? '开始跟踪需导入包含水平标定的工作流。' :
      '当前工作流缺少关节原点。重新导入工作流后可自动收回。');
    text('armTag', vector(data.tag_xyz_mm));
    text('armOptical', vector(data.target_camera_mm));
    text('armTarget', vector(data.target_uvh_mm));
    text('armProposed', vector(data.proposed_ticks, 0));
    text('armCommand', vector(data.command_ticks, 0));
    text('armPitch', number(data.level_command_pitch_deg));
    text('armTiming', [data.lookup_ms, data.ready_to_write_ms, data.frame_to_write_ms].map(milliseconds).join(' / '));
    text('armPortStatus', data.config.serial_device + ' @ ' + data.config.serial_baud +
      ' · ' + (data.serial_verified ? '六轴已核对' : '关闭或待核对') + ' · ' + data.tx_frames + ' 帧');
    text('armWorkflow', ws ? ws.name + ' · ' + ws.model_frame : data.import_error || '尚未导入工作流');
    if (!dirty) {
      const menu = form.elements.serial_device;
      const devices = [...new Set([data.config.serial_device, ...data.serial_ports])];
      if (devices.join() !== [...menu.options].map(option => option.value).join()) {
        menu.replaceChildren(...devices.map(path => new Option(
          (/^\/dev\/ttyS\d+$/.test(path) ? 'UART' + path.slice(9) + ' · ' : '') + path, path)));
      }
      for (const [key, value] of Object.entries(data.config)) if (form.elements[key]) form.elements[key].value = value;
    }
    if (ws && follow.checked && Number.isFinite(data.target_uvh_mm?.[2])) {
      const [low, high] = ws.heights_mm;
      slider.value = String(Math.max(0, Math.min(48, Math.round(48 * (data.target_uvh_mm[2] - low) / (high - low)))));
    }
    actions();
    updateSlice();
    redraw();
  }

  async function send(path, body, pending) {
    busy = true;
    if (path === '/start') text('armMode', '正在启动 / 0 ms');
    const gripperAction = path === '/grasp' || path === '/release';
    graspFeedback = gripperAction ? pending : '';
    actions();
    if (!gripperAction) text('armFeedback', pending);
    try {
      const data = await request(path, {method: 'POST', headers: {'Content-Type': 'application/json'}, body});
      if (path === '/config') dirty = false;
      render(data);
      if (path === '/grasp') graspFeedback = '已请求精确抓取，等待夹爪确认';
      else if (path === '/release') graspFeedback = `夹爪舵机已确认松开指令（${data.release_ticks} ticks）`;
      else text('armFeedback', path === '/import' ? '工作流已导入，反向表已生成' :
        path === '/clear' ? '反向表已清除，追踪参数已保留' :
        path === '/config' ? '参数已保存' : data.message);
    } catch (error) {
      if (gripperAction) graspFeedback = error.message;
      else text('armFeedback', error.message);
    }
    finally { busy = false; actions(); }
  }

  byId('armEmergency').onclick = async () => {
    text('abortStatus', '正在请求急停…');
    try {
      render(await request('/emergency', {method:'POST', headers:{'Content-Type':'application/json'},body:'{}'}));
    } catch (e) { text('abortStatus', '急停未确认，请重试。'+e.message); }
  };
  post.oninput = () => { postDirty=true; actions(); text('postFeedback','尚未保存'); };
  post.onsubmit = async event => {
    event.preventDefault();
    const body = Object.fromEntries([...new FormData(post)].map(([k,v])=>[k,Number(v)]));
    busy=true; actions();
    try {
      const data=await request('/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
      postDirty=false;render(data);text('postFeedback','已保存，下一轮抓取生效。');
    } catch(e) {text('postFeedback',e.message);}
    finally {busy=false;actions();}
  };
  form.addEventListener('input', () => {
    dirty = true;
    const {min_height_mm: low, max_height_mm: high} = form.elements;
    high.setCustomValidity(high.valueAsNumber < low.valueAsNumber ? '高度上限不能低于下限' : '');
    actions();
  });
  form.addEventListener('submit', event => {
    event.preventDefault();
    const body = Object.fromEntries([...new FormData(form)].map(([key, value]) =>
      [key, key === 'serial_device' ? value : Number(value)]));
    send('/config', JSON.stringify(body), '正在保存');
  });
  file.addEventListener('change', actions);
  byId('armImport').addEventListener('click', () => {
    if (file.files[0]) send('/import', file.files[0], '正在解析工作流并生成反向表…');
  });
  byId('armClear').addEventListener('click', () => {
    const key = state?.workspace?.key || '';
    if (window.confirm('清除板卡上当前的工作流反向表？串口和追踪参数会保留。')) {
      send('/clear', JSON.stringify({workflow_key: key}), '正在清除反向表');
    }
  });
  byId('armStart').addEventListener('click', () => send('/start', '{}', '正在核对舵机配置并准备回原点'));
  byId('armStop').addEventListener('click', () => send('/stop', '{}', '正在停止发送'));
  byId('armGrasp').addEventListener('click', () => send('/grasp', '{}', '正在收紧夹爪'));
  byId('armRelease').addEventListener('click', () => send('/release', '{}', '正在松开夹爪'));
  follow.addEventListener('change', () => { if (state) render(state); });
  slider.addEventListener('input', () => { updateSlice(); redraw(); });

  async function poll() {
    if (!document.hidden && !busy) {
      try {
        const next = await request('', {signal: AbortSignal.timeout(2500)});
        if (!busy) render(next);
      } catch (error) {
        if (!busy) {
          text('armState', '机械臂状态读取失败 · ' + error.message);
          text('armGraspFeedback', '暂时无法读取夹爪状态');
          byId('armStart').disabled = true;
          byId('armGrasp').disabled = true;
          byId('armRelease').disabled = true;
        }
      }
    }
    setTimeout(poll, overviewVisible() || state?.enabled ? 125 : 500);
  }
  poll();
})();

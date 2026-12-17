'use strict';

(() => {
  const get = (id) => document.getElementById(`vision-${id}`);
  const offsets = [...get('offset').querySelectorAll('input')];
  const canvas = get('plot');
  const context = canvas.getContext('2d');
  const height = get('height');
  let status = {};
  let lease;
  let initialized = false;
  let busy = false;
  let error = '';
  let workspace;
  let slice;
  let planeHeight;
  let sliceTimer;
  let loadingSlice = false;
  let slicePending = false;
  let sendHeight = false;
  let sliceError = '';
  let feedback;
  let feedbackAt = 0;
  let feedbackMessage = '';
  let target;
  let appliedTarget;
  let queued;
  let sending = false;
  let pointer = null;
  let sequence = 0;
  let dragError = '';
  let revision = 0;

  const active = () => Boolean(lease && !busy && slice && slice.height_mm === planeHeight);
  const format = (point) => point ? `${point.map((value) => value.toFixed(1)).join(' / ')} mm` : '—';

  function view() {
    const [u, v] = workspace.low_uv_mm;
    const [width, depth] = workspace.size.map((count) => count * workspace.step_mm);
    const scale = Math.min((canvas.width - 101) / width, (canvas.height - 73) / depth);
    const left = (canvas.width - width * scale) / 2 + 15;
    const top = (canvas.height - depth * scale) / 2 - 8;
    return {
      scale, left, top, width, depth,
      pixel: ([x, y]) => [left + (x - u) * scale, top + (v + depth - y) * scale],
      uv: ([x, y]) => [u + (x - left) / scale, v + depth - (y - top) / scale],
    };
  }

  function drawMarker(projection, point, color, ring = false) {
    if (!point) return;
    const [x, y] = projection.pixel(point);
    if (x < 6 || x > canvas.width - 6 || y < 6 || y > canvas.height - 6) return;
    context.beginPath();
    context.arc(x, y, ring ? 8 : 6, 0, Math.PI * 2);
    context.fillStyle = color;
    context.strokeStyle = ring ? color : '#101923';
    context.lineWidth = 2.5;
    if (!ring) context.fill();
    context.stroke();
  }

  function renderTracking() {
    context.clearRect(0, 0, canvas.width, canvas.height);
    canvas.dataset.active = active();
    height.disabled = !workspace;
    get('height-value').value = workspace ? planeHeight.toFixed(1) : '—';
    const current = !status.follow && feedback && performance.now() - feedbackAt <= 1200 ? feedback : null;
    const actual = current?.reference_uvh_mm;
    const tag = current?.uvh_mm;
    get('actual').textContent = format(actual);
    get('tag-position').textContent = format(tag);
    get('drag-target').textContent = format(target);
    get('tracking-error').textContent = actual && appliedTarget ?
      `${Math.hypot(...actual.map((value, i) => value - appliedTarget[i])).toFixed(1)} mm` : '—';
    get('live-state').textContent = workspace && !status.follow && !actual ? (feedbackMessage || (tag ?
      '当前姿态暂无可用的安装偏移修正，显示 Tag 中心。' : '等待新的 AprilTag 检测帧')) : '';
    get('drag-error').textContent = dragError;
    get('drag-error').hidden = !dragError;
    if (!workspace) {
      get('slice-state').textContent = '等待视觉对齐标定';
      return;
    }
    const projection = view();
    const { scale, left, top, width, depth, pixel } = projection;
    const [u, v] = workspace.low_uv_mm;
    const spacing = workspace.step_mm * scale;
    const right = left + width * scale;
    const bottom = top + depth * scale;
    const mask = slice?.mask;
    get('slice-state').textContent = sliceError || (!mask ? '正在计算水平切片' :
      mask.some((row) => row.includes(1)) ? `蓝区网格 ${workspace.step_mm} mm` : '当前高度没有可拖动的区域');
    context.fillStyle = '#3475ba';
    mask?.forEach((row, j) => row.forEach((reachable, i) => {
      if (reachable) context.fillRect(left + i * spacing, bottom - (j + 1) * spacing, spacing + .3, spacing + .3);
    }));
    context.strokeStyle = '#829bbb45';
    context.lineWidth = 1;
    context.font = '14px system-ui, sans-serif';
    context.fillStyle = '#a4b3c4';
    const unit = Math.max(width, depth) / 6;
    const tick = unit > 50 ? 100 : unit > 25 ? 50 : unit > 10 ? 25 : unit > 5 ? 10 : 5;
    context.beginPath();
    for (let x = Math.ceil(u / tick) * tick; x <= u + width; x += tick) {
      const [px] = pixel([x, v]);
      context.moveTo(px, top);
      context.lineTo(px, bottom);
      context.fillText(x, px - 11, bottom + 18);
    }
    for (let y = Math.ceil(v / tick) * tick; y <= v + depth; y += tick) {
      const [, py] = pixel([u, y]);
      context.moveTo(left, py);
      context.lineTo(right, py);
      context.fillText(y, left - 40, py + 4);
    }
    context.stroke();
    context.strokeRect(left, top, right - left, bottom - top);
    context.fillText('V (mm)', left - 38, top - 10);
    context.fillText('U (mm)', right - 48, bottom + 38);
    drawMarker(projection, tag, '#a3acc9');
    drawMarker(projection, actual, '#6ce5c7');
    drawMarker(projection, target?.[2] === planeHeight ? target : null, '#ffc389', true);
  }

  function updateWorkspace(next) {
    if (next?.key === workspace?.key) return;
    workspace = next;
    slice = target = appliedTarget = queued = feedback = undefined;
    sendHeight = false;
    feedbackAt = 0;
    feedbackMessage = sliceError = dragError = '';
    pointer = null;
    if (!workspace) return;
    const [low, high] = workspace.heights_mm;
    height.min = 0;
    height.max = Math.max(1, Math.ceil((high - low) / 2));
    height.step = 1;
    height.value = Math.round(Number(height.max) / 2);
    changeHeight();
  }

  function changeHeight() {
    if (!workspace) return;
    const [low, high] = workspace.heights_mm;
    const value = height.valueAsNumber;
    planeHeight = value === Number(height.max) ? high : low + (high - low) * value / Number(height.max);
    slice = queued = undefined;
    sendHeight = false;
    sliceError = dragError = '';
    clearTimeout(sliceTimer);
    sliceTimer = setTimeout(() => {
      slicePending = true;
      loadSlice();
    }, 65);
    renderTracking();
  }

  async function loadSlice() {
    if (loadingSlice) return;
    loadingSlice = true;
    try {
      while (slicePending && workspace) {
        slicePending = false;
        const current = workspace;
        const requested = planeHeight;
        try {
          const next = await request(`vision/slice?height_mm=${encodeURIComponent(requested)}`);
          if (workspace === current && planeHeight === requested && next.key === current.key) {
            slice = next;
            if (sendHeight) commitHeight();
          }
        } catch (exc) {
          if (workspace === current && planeHeight === requested) sliceError = exc.message;
        }
      }
    } finally {
      loadingSlice = false;
      renderTracking();
    }
  }

  function move([u, v]) {
    if (!active()) return false;
    const cell = [u, v].map((value, i) => Math.floor((value - workspace.low_uv_mm[i]) / workspace.step_mm));
    if (!slice.mask[cell[1]]?.[cell[0]]) return false;
    const center = cell.map((value, i) => workspace.low_uv_mm[i] + (value + .5) * workspace.step_mm);
    if (target?.[0] === center[0] && target[1] === center[1] && target[2] === planeHeight && !dragError) return true;
    target = queued = [...center, planeHeight];
    dragError = '';
    renderTracking();
    flushTargets();
    return true;
  }

  function commitHeight() {
    sendHeight = false;
    if (target && active() && !move(target)) {
      dragError = '末次目标在此高度超出蓝区，机械臂保持末次指令';
      renderTracking();
    }
  }

  async function flushTargets() {
    if (sending) return;
    sending = true;
    try {
      while (queued && active()) {
        const point = queued;
        const owner = lease;
        queued = undefined;
        try {
          const payload = workspace.metric_targets ? { workspace_key: workspace.key, uvh_mm: point } : {
            frame_id: status.model.frame_id,
            vision_xyz_mm: [0, 1, 2].map((axis) => point.reduce((sum, value, i) =>
              sum + value * workspace.axes_camera[i][axis], 0)),
          };
          const result = await request('vision/target', { ...owner, sequence: ++sequence, ...payload });
          if (lease === owner && !busy) {
            appliedTarget = result.uvh_mm ?? point;
            dragError = '';
          }
        } catch (exc) {
          if (lease === owner && !busy) dragError = exc.message;
        }
        if (queued) await new Promise((resolve) => setTimeout(resolve, 25));
      }
    } finally {
      sending = false;
      renderTracking();
    }
  }

  function pointerPoint(event) {
    const box = canvas.getBoundingClientRect();
    return view().uv([(event.clientX - box.left) * canvas.width / box.width,
      (event.clientY - box.top) * canvas.height / box.height]);
  }

  canvas.addEventListener('pointerdown', (event) => {
    if (!active() || pointer !== null || event.button !== 0) return;
    pointer = event.pointerId;
    canvas.setPointerCapture(pointer);
    move(pointerPoint(event));
  });
  canvas.addEventListener('pointermove', (event) => {
    if (event.pointerId === pointer && active()) move(pointerPoint(event));
  });
  canvas.addEventListener('pointerup', (event) => {
    if (event.pointerId !== pointer) return;
    if (active()) move(pointerPoint(event));
    pointer = null;
  });
  const releasePointer = (event) => { if (event.pointerId === pointer) pointer = null; };
  canvas.addEventListener('pointercancel', releasePointer);
  canvas.addEventListener('lostpointercapture', releasePointer);
  canvas.addEventListener('keydown', (event) => {
    const shift = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowDown: [0, -1], ArrowUp: [0, 1] }[event.key];
    if (!active() || !target || !shift) return;
    event.preventDefault();
    move(shift.map((value, i) => target[i] + value * workspace.step_mm));
  });
  height.oninput = changeHeight;
  height.onchange = () => {
    if (slice) commitHeight();
    else sendHeight = true;
  };

  function render() {
    get('state').textContent = status.collecting ? '正在采样' : status.follow ? '飞机实时追踪已启用' :
      status.tracking ? '视觉控制已启用' :
      status.stale ? '动捕原点已改变，请重新对齐' : status.model ? '视觉查表可用' :
      !status.space_ready || !status.samples_ready ? '等待已保存的 yaw 切片标定' :
      !status.source_ready ? '等待配置 tag 识别接口' : '等待视觉配对';
    get('fields').disabled = busy || !status.ready;
    const poseSource = get('pose-source').value;
    const manualEnd = get('manual-end').checked;
    get('end-help').hidden = !manualEnd || get('manual-end').closest('label').hidden;
    const endText = (ticks) => ticks?.map(t => t ?? '—').join(' / ') ?? '—';
    get('end-info').textContent = `腕旋转 / 夹爪当前回读 ${endText(status.current_end_ticks)} ticks` +
      (status.end_ticks ? ` · 本轮基准 ${endText(status.end_ticks)} ticks` : '');
    const canTranslate = poseSource === 'mocap' && status.origin_shift_mm != null;
    const sourceChanged = status.settings && (Boolean(status.settings.manual_end) !== manualEnd ||
      (status.settings.pose_source ?? 'saved') !== poseSource);
    const mocapSupported = status.pose_sources?.includes('mocap');
    get('mocap-source').disabled = !mocapSupported;
    get('collect').disabled = Boolean(status.model || status.needs_restart || sourceChanged || (poseSource === 'mocap' && !mocapSupported));
    get('restart').hidden = !status.settings;
    get('restart').disabled = poseSource === 'mocap' && !mocapSupported;
    get('tolerance-field').hidden = poseSource === 'mocap';
    get('tolerance').disabled = poseSource === 'mocap';
    get('source-hint').textContent = [
      canTranslate ? `已自动使用最新动捕原点，与初始原点相距 ${status.origin_shift_mm.toFixed(1)} mm。` : '',
      status.needs_restart ? '旧配对未记录角点，请选择“重新标定”。' :
        sourceChanged ? '切换真值来源或末端模式后，请选择“重新标定”。' : '',
    ].filter(Boolean).join(' ');
    get('corners').textContent = [
      `任一角点距画面边缘 ≤ ${status.edge_margin_px} px 的帧均剔除。`,
      status.corners_px ? `最近配对角点（px）${status.corners_px.map(([x, y]) => `(${x.toFixed(1)}, ${y.toFixed(1)})`).join(' ')}` : '',
    ].filter(Boolean).join(' ');
    get('source-hint').hidden = !get('source-hint').textContent;
    get('offset').hidden = get('auto').checked;
    offsets.forEach((input) => { input.disabled = get('auto').checked; });
    get('query').disabled = busy || !status.model || !status.space_ready;
    get('start').disabled = busy || !status.model || !status.motion_ready;
    get('send').disabled = busy || !lease;
    get('stop').disabled = busy || !(status.collecting || status.tracking || lease);
    const follow = status.follow;
    get('stop').textContent = follow ? '停止发送' : '停止并保持';
    get('follow').disabled = busy || !status.follow_ready;
    get('aircraft-stop').disabled = busy || !follow;
    for (const field of ['tag', 'speed', 'acceleration','length','angle','height']) get(`aircraft-${field}`).disabled = busy || Boolean(follow);
    get('aircraft-center').textContent = format(status.aircraft_center_mm);
    const ext = follow?.extension ?? ['length','angle','height'].map(k => get('aircraft-' + k).valueAsNumber);
    get('aircraft-offset').textContent = ext.every(Number.isFinite) ? `${ext[0].toFixed(3)} mm / ${ext[1]}° / ${ext[2]} mm` : '—';
    get('aircraft-position').textContent = format(follow?.tag_xyz_mm);
    get('aircraft-target').textContent = format(follow?.target_xyz_mm);
    get('aircraft-state').textContent = follow ? [follow.state,
      follow.command_ticks ? `已下发 ID 1–4 · ${follow.command_ticks.join(', ')} ticks` : '',
      follow.receive_to_send_ms != null ? `收帧到下发 ${follow.receive_to_send_ms.toFixed(1)} ms` : ''].filter(Boolean).join(' · ') :
      status.aircraft_error || '取下机械臂 Tag，保留飞机 Tag。';
    const coverage = status.coverage;
    get('progress').textContent = [status.progress, status.pairs ?
      `${status.needs_restart ? '旧版配对（未检查角点）' : '有效配对'} ${status.pairs} 个` : '',
      coverage ? `yaw 覆盖 ${coverage.covered_slices}/${coverage.required_slices} 片 · 离平面 RMS ${coverage.spread_mm.toFixed(1)} mm` : '',
      status.history_skipped ? `跳过历史不可用位姿 ${status.history_skipped} 个` : '',
      status.edge_skipped ? `角点贴边跳过 ${status.edge_skipped} 个位置` : '',
      status.rejected_pairs ? `隔离离群配对 ${status.rejected_pairs} 个` : '']
      .filter(Boolean).join(' · ');
    get('error').textContent = error || status.error || '';
    get('error').hidden = !get('error').textContent;
    const model = status.model;
    const kinds = { rigid: '刚体', similarity: '统一尺度', quadratic_depth: '二次深度', mocap_pose: '动捕姿态与四角点联合' };
    const modelSource = model?.pose_source === 'mocap' ? '实时动捕真值' : '已存标定位姿';
    get('model').textContent = model ? `${model.frame_id} · ${modelSource} · ${kinds[model.kind] || '刚体'} · 拟合 RMS ${model.rms_mm.toFixed(2)} mm · 最大误差 ${model.max_error_mm.toFixed(2)} mm` : '';
    const validation = Object.entries(status.validation ?? {}).map(([kind, score]) => score.error ?
      `${kinds[kind]} ${score.error}` : `${kinds[kind]} RMS ${score.rms_mm.toFixed(1)} / 最大 ${score.max_error_mm.toFixed(1)} mm`);
    const stamp = JSON.stringify(status.validation);
    if (stamp !== trendData) {
      trendData = stamp;
      const select = get('trend-kind');
      const prior = select.value;
      const keys = Object.keys(kinds).filter(key => status.validation?.[key]?.trends);
      get('trends').hidden = !keys.length;
      select.replaceChildren(...keys.map(key => new Option(kinds[key],key)));
      select.value = keys.includes(prior) ? prior : keys.at(-1) || '';
      renderTrends();
    }
    const joint = status.validation?.mocap_pose;
    if (joint?.tag_offset_body_mm) {
      validation.push('联合拟合角点射线残差 RMS '+joint.corner_rms_mm.toFixed(2)+' mm，安装偏移估计 ('+
        joint.tag_offset_body_mm.map(v => v.toFixed(2)).join(', ')+') mm');
    }
    get('validation').textContent = validation.length ?
      `${status.needs_restart ? '旧版记录 · ' : ''}空间留出验证 · ${validation.join(' · ')}` : '';
    renderTracking();
  }

  let trendData;
  const trendAxes = {depth:'相机深度 mm', u:'画面横坐标 px', v:'画面纵坐标 px',
    radius:'距主点半径 px', pitch:'相对原点俯仰 °'};
  function renderTrends() {
    const score = status.validation?.[get('trend-kind').value];
    const axis = get('trend-axis');
    for (const option of axis.options) option.disabled = !score?.trends?.[option.value];
    if (!score?.trends?.[axis.value]) axis.value = Object.keys(score?.trends || {})[0] || '';
    const bins = score?.trends?.[axis.value] || [];
    const chart = get('trend-chart');
    const ctx = chart.getContext('2d');
    ctx.clearRect(0, 0, chart.width, chart.height);
    const rows = get('trend-body');
    rows.replaceChildren();
    if (!bins.length) return;
    const peak = Math.max(1, Math.ceil(Math.max(...bins.map(b => b.rms || 0))));
    const colors = ['#fbad5c','#67d9b1','#7dbbff','#f2f6fc'];
    ctx.font = '17px sans-serif';
    ctx.textAlign = 'right';
    for (const value of [peak, 0, -peak]) {
      const y = 110 - value / peak * 94;
      ctx.fillStyle = '#aabacc';
      ctx.fillText(value, 40, y+6);
      ctx.fillStyle = value ? '#344453' : '#728292';
      ctx.fillRect(48, y, 548, 1);
    }
    const x = i => 48 + (i+.5)*548/bins.length;
    bins.forEach((b,i) => {
      const tr = rows.insertRow();
      const values = [b.lo.toFixed(1)+'–'+b.hi.toFixed(1), b.n,
        ...(b.n ? [...b.bias,b.rms].map(v => v.toFixed(2)) : ['—','—','—','—'])];
      values.forEach(v => { tr.insertCell().textContent = v; });
      if (b.n < 4) tr.style.opacity = '.65';
      ctx.fillStyle = '#c6d4df';
      ctx.textAlign = 'center';
      ctx.fillText(((b.lo+b.hi)/2).toFixed(1), x(i), 234);
    });
    colors.forEach((color,k) => {
      let prev;
      bins.forEach((b,i) => {
        if (!b.n) { prev = null; return; }
        const y = 110 - (k === 3 ? b.rms : b.bias[k])/peak * 94;
        ctx.strokeStyle = ctx.fillStyle = color;
        ctx.lineWidth = 2.5;
        if (prev) {
          ctx.beginPath(); ctx.moveTo(...prev); ctx.lineTo(x(i),y); ctx.stroke();
        }
        ctx.beginPath(); ctx.arc(x(i),y,4,0,2*Math.PI); ctx.fill();
        prev = [x(i),y];
      });
    });
  }
  for (const field of ['trend-axis','trend-kind']) get(field).onchange = renderTrends;
  for (const [key,label] of Object.entries(trendAxes)) get('trend-axis').add(new Option(label,key));

  async function refresh() {
    const current = revision;
    const next = await request('vision');
    if (current !== revision) return;
    status = next;
    if (lease && (!status.tracking || lease.session !== status.session)) {
      lease = appliedTarget = queued = undefined;
      pointer = null;
      if (status.error) dragError = status.error;
    }
    updateWorkspace(status.workspace);
    if (!initialized) {
      initialized = true;
      const values = status.settings;
      get('manual-end').checked = Boolean(values?.manual_end);
      if (values) {
        get('tag').value = values.tag_id;
        get('count').value = status.model ? values.pairs : (values.pairs === 24 ? 96 : values.pairs);
        get('radius').value = values.step_mm;
        get('pose-source').value = values.pose_source ?? 'saved';
        get('tolerance').value = values.reference_tolerance_ticks ?? 48;
        get('auto').checked = values.tag_offset_body_mm == null;
        if (values.tag_offset_body_mm) offsets.forEach((input, i) => { input.value = values.tag_offset_body_mm[i]; });
      }
    }
  }

  async function perform(action) {
    if (busy) return;
    busy = true;
    revision += 1;
    error = '';
    render();
    try {
      await action();
      await refresh();
    } catch (exc) {
      error = exc.message;
    } finally {
      busy = false;
      render();
    }
  }

  get('auto').onchange = render;
  get('pose-source').onchange = render;
  get('manual-end').onchange = render;
  get('calibration').onsubmit = (event) => {
    event.preventDefault();
    perform(() => request('vision/collect', {
      session: status.session, restart: event.submitter === get('restart'),
      tag_id: get('tag').valueAsNumber, pairs: get('count').valueAsNumber,
      step_mm: get('radius').valueAsNumber,
      pose_source: get('pose-source').value,
      manual_end: get('manual-end').checked,
      ...(get('pose-source').value === 'saved' ? { reference_tolerance_ticks: get('tolerance').valueAsNumber } : {}),
      tag_offset_body_mm: get('auto').checked ? null : offsets.map((input) => input.valueAsNumber),
    }));
  };
  get('start').onclick = () => perform(async () => {
    const session = status.session;
    const { token } = await request('vision/start', { session });
    lease = { session, token };
    sequence = 0;
    target = appliedTarget = queued = undefined;
    dragError = '';
  });
  get('aircraft').onsubmit = (event) => {
    event.preventDefault();
    perform(async () => {
      await request('vision/follow', { session: status.session, tag_id: get('aircraft-tag').valueAsNumber,
        extension_mm: get('aircraft-length').valueAsNumber, extension_deg: get('aircraft-angle').valueAsNumber,
        extension_z_mm: get('aircraft-height').valueAsNumber,
        speed: get('aircraft-speed').valueAsNumber, acceleration: get('aircraft-acceleration').valueAsNumber });
      lease = target = appliedTarget = queued = feedback = undefined;
      dragError = '';
    });
  };
  get('stop').onclick = get('aircraft-stop').onclick = () => perform(async () => {
    queued = undefined;
    pointer = null;
    await request('vision/stop', lease || { session: status.session });
    lease = appliedTarget = undefined;
  });
  get('control').onsubmit = (event) => {
    event.preventDefault();
    const sending = event.submitter === get('send');
    perform(async () => {
      const vision_xyz_mm = ['x', 'y', 'z'].map((axis) => get(axis).valueAsNumber);
      if (sending) queued = undefined;
      const result = await request(sending ? 'vision/target' : 'vision/query', {
        ...(sending ? { ...lease, sequence: ++sequence } : {}), vision_xyz_mm,
      });
      if (sending && workspace) {
        target = result.uvh_mm ?? workspace.axes_camera.map((axis) =>
          axis.reduce((sum, value, i) => sum + value * vision_xyz_mm[i], 0));
        appliedTarget = target;
        dragError = '';
      }
      const point = result.relative_xyz_mm.map((value) => value.toFixed(1)).join(', ');
      get('result').textContent = `机械臂 XYZ ${point} mm · ${sending ? '已下发' : '预测'} ID 1–4 · ${result.command_ticks.join(', ')} ticks`;
    });
  };
  async function poll() {
    if (!busy) {
      const current = revision;
      try {
        await refresh();
      } catch (exc) {
        if (current === revision) {
          status = {};
          error = exc.message;
          queued = undefined;
          pointer = null;
          updateWorkspace(null);
        }
      }
      render();
    }
    setTimeout(poll, status.follow ? 200 : 600);
  }
  async function pollFeedback() {
    const current = workspace;
    try {
      if (current && !status.follow) {
        const response = await request('vision/live');
        if (!status.follow && workspace === current && response.key === current.key) {
          if (!response.pose || response.pose.timestamp_us !== feedback?.timestamp_us) feedbackAt = performance.now();
          feedback = response.pose;
          feedbackMessage = response.message || '';
        }
      }
    } catch (exc) {
      if (workspace === current) {
        feedback = undefined;
        feedbackMessage = exc.message;
      }
    } finally {
      renderTracking();
      setTimeout(pollFeedback, lease ? 120 : current ? 250 : 600);
    }
  }
  poll();
  pollFeedback();
})();

'use strict';

(() => {
  const get = (id) => document.getElementById(`plane-control-${id}`);
  const canvas = get('plot');
  const ctx = canvas.getContext('2d');
  const base = document.createElement('canvas');
  base.width = canvas.width;
  base.height = canvas.height;
  const background = base.getContext('2d');
  const speed = get('speed');
  const calibration = get('calibration');
  const boundsInputs = [...calibration.querySelectorAll('input[type=number]')];
  const thresholdForm = get('threshold-form');
  const thresholdInputs = new Map();
  let state = {};
  let model;
  let viewKey;
  let boundsTouched = false;
  let thresholdsTouched = false;
  let settingsEpoch;
  let view;
  let lease;
  let latestPosition;
  let target;
  let queued;
  let sending = false;
  let operation = false;
  let pointer = null;
  let error = '';

  const dot = (left, right) => left.reduce((sum, coordinate, i) => sum + coordinate * right[i], 0);
  const difference = (left, right) => left.map((coordinate, i) => coordinate - right[i]);
  const format = (point) => point ? `${point.map((x) => x.toFixed(1)).join(', ')} mm` : '—';
  const active = () => Boolean(lease && !operation);
  const domainParts = () => model.domain.parts ?? [model.domain];
  const verifiedPoints = () => model.domain.verified_points ?? [];
  const collecting = () => state.supplementing || state.calibrating || state.sparse_sampling;

  function loadThresholds(groups, values) {
    if (!groups || !values) return;
    if (!thresholdInputs.size) {
      for (const [title, entries] of Object.entries(groups)) {
        const group = document.createElement('details');
        group.open = title === '停稳与水平';
        const summary = document.createElement('summary');
        summary.textContent = title;
        const fields = document.createElement('div');
        fields.className = 'sampling-options';
        for (const [key, spec] of Object.entries(entries)) {
          const label = document.createElement('label');
          label.textContent = spec.label;
          const input = document.createElement('input');
          Object.assign(input, {type: 'number', name: key, min: spec.min, max: spec.max, step: spec.step, required: true});
          label.append(input);
          fields.append(label);
          thresholdInputs.set(key, input);
        }
        group.append(summary, fields);
        get('threshold-groups').append(group);
      }
    }
    if (!thresholdsTouched) {
      for (const [key, input] of thresholdInputs) input.value = values[key];
    }
  }

  function thresholdValues() {
    for (const input of thresholdInputs.values()) {
      if (!input.validity.valid) {
        input.closest('details').open = true;
        get('thresholds').open = true;
        input.reportValidity();
        throw new Error('请检查采样门限的取值');
      }
    }
    return Object.fromEntries([...thresholdInputs].map(([name, input]) => [name, input.valueAsNumber]));
  }

  function inside(uv) {
    return domainParts().some((part) => part.halfspaces.every(([a, b, c]) => a * uv[0] + b * uv[1] + c <= 1e-8));
  }

  function nearestPoint(uv) {
    if (inside(uv)) return uv;
    let result;
    let distance = Infinity;
    const edges = model.domain.edges_uv_mm ?? domainParts().flatMap(({ vertices_uv_mm: polygon }) =>
      polygon.map((point, i) => [point, polygon[(i + 1) % polygon.length]]));
    for (const [a, b] of edges) {
      const edge = difference(b, a);
      const fraction = Math.max(0, Math.min(1, dot(difference(uv, a), edge) / dot(edge, edge)));
      const point = a.map((coordinate, j) => coordinate + fraction * edge[j]);
      const offset = difference(uv, point);
      const squared = dot(offset, offset);
      if (squared < distance) {
        result = point;
        distance = squared;
      }
    }
    for (const { uv_mm: point } of verifiedPoints()) {
      const offset = difference(uv, point);
      const squared = dot(offset, offset);
      if (squared < distance) {
        result = point;
        distance = squared;
      }
    }
    return result;
  }

  function livePoint() {
    if (!model || !latestPosition) return null;
    const { origin_xyz_mm: origin, u_axis: u, v_axis: v } = model.plane;
    const offset = difference(latestPosition, origin);
    return [dot(offset, u), dot(offset, v)];
  }

  function makeView() {
    background.clearRect(0, 0, base.width, base.height);
    view = null;
    if (!model) return;
    const [[minU, maxU], [minV, maxV]] = model.domain.bounds_uv_mm;
    const extra = model.supplemental_uv_mm ?? [];
    const [[rectLeft, rectRight], [rectBottom, rectTop]] = state.patch?.bounds_uv_mm ?? model.domain.bounds_uv_mm;
    const left = Math.min(minU, rectLeft, ...extra.map(([u]) => u));
    const right = Math.max(maxU, rectRight, ...extra.map(([u]) => u));
    const bottom = Math.min(minV, rectBottom, ...extra.map(([, v]) => v));
    const top = Math.max(maxV, rectTop, ...extra.map(([, v]) => v));
    const scale = Math.min((base.width - 112) / (right - left), (base.height - 106) / (top - bottom));
    const middle = [(left + right) / 2, (top + bottom) / 2];
    const center = [base.width / 2 + 13, base.height / 2 - 4];
    const pixel = ([u, v]) => [center[0] + (u - middle[0]) * scale, center[1] - (v - middle[1]) * scale];
    const uv = ([x, y]) => [middle[0] + (x - center[0]) / scale, middle[1] - (y - center[1]) / scale];
    view = { pixel, uv };

    const interval = Math.max(right - left, top - bottom) > 220 ? 50 : 25;
    const limits = [uv([34, base.height - 26]), uv([base.width - 21, 17])];
    background.font = '15px system-ui, sans-serif';
    background.fillStyle = '#93a4b7';
    background.strokeStyle = '#253447';
    background.lineWidth = 1;
    for (let u = Math.ceil(limits[0][0] / interval) * interval; u <= limits[1][0]; u += interval) {
      const [x] = pixel([u, 0]);
      background.beginPath();
      background.moveTo(x, 17);
      background.lineTo(x, base.height - 26);
      background.stroke();
      background.fillText(u, x - 13, base.height - 8);
    }
    for (let v = Math.ceil(limits[0][1] / interval) * interval; v <= limits[1][1]; v += interval) {
      const [, y] = pixel([0, v]);
      background.beginPath();
      background.moveTo(34, y);
      background.lineTo(base.width - 21, y);
      background.stroke();
      background.fillText(v, 7, y + 5);
    }
    background.beginPath();
    for (const { vertices_uv_mm: polygon } of domainParts()) {
      background.moveTo(...pixel(polygon[0]));
      for (const point of polygon.slice(1)) background.lineTo(...pixel(point));
      background.closePath();
    }
    background.fillStyle = '#254655';
    background.fill();
    if (model.domain.edges_uv_mm) {
      background.beginPath();
      for (const [start, end] of model.domain.edges_uv_mm) {
        background.moveTo(...pixel(start));
        background.lineTo(...pixel(end));
      }
    }
    background.strokeStyle = '#76bfd0';
    background.lineWidth = 2.5;
    background.stroke();
    if (state.patch_bounds_uv_mm) {
      const [[uMin, uMax], [vMin, vMax]] = state.patch_bounds_uv_mm;
      const [lx, ty] = pixel([uMin, vMax]);
      const [rx, by] = pixel([uMax, vMin]);
      background.save();
      background.setLineDash([7, 5]);
      background.strokeStyle = '#ffc389';
      background.lineWidth = 1.7;
      background.strokeRect(lx, ty, rx - lx, by - ty);
      background.restore();
    }
    background.fillStyle = '#7f9aa7';
    for (const point of model.points_uv_mm) {
      const [x, y] = pixel(point);
      background.fillRect(x - 1.5, y - 1.5, 3, 3);
    }
    background.fillStyle = '#8cabe7';
    for (const point of model.supplemental_uv_mm ?? []) {
      const [x, y] = pixel(point);
      background.fillRect(x - 2.6, y - 2.6, 5.2, 5.2);
    }
    background.fillStyle = '#76bfd0';
    for (const { uv_mm: point } of verifiedPoints()) {
      const [x, y] = pixel(point);
      background.fillRect(x - 2, y - 2, 4, 4);
    }
    const half = (state.patch?.spacing_mm ?? 15) / 2;
    background.fillStyle = 'rgba(255, 107, 107, 0.31)';
    background.strokeStyle = 'rgba(255, 136, 136, 0.75)';
    background.lineWidth = 1;
    for (const [u, v] of state.patch?.unreachable_uv_mm ?? []) {
      const [x, top] = pixel([Math.max(rectLeft, u - half), Math.min(rectTop, v + half)]);
      const [right, bottom] = pixel([Math.min(rectRight, u + half), Math.max(rectBottom, v - half)]);
      background.fillRect(x, top, right - x, bottom - top);
      background.beginPath();
      background.moveTo(x, bottom);
      background.lineTo(right, top);
      background.stroke();
    }
    background.strokeStyle = '#ffc389';
    background.lineWidth = 1.8;
    for (const point of state.patch?.failed_uv_mm ?? []) {
      const [x, y] = pixel(point);
      background.beginPath();
      background.moveTo(x - 4, y - 4);
      background.lineTo(x + 4, y + 4);
      background.moveTo(x - 4, y + 4);
      background.lineTo(x + 4, y - 4);
      background.stroke();
    }
    background.strokeStyle = '#d9b2ff';
    for (const point of state.patch?.deferred_uv_mm ?? []) {
      const [x, y] = pixel(point);
      background.beginPath();
      background.moveTo(x, y - 4);
      background.lineTo(x + 4, y);
      background.lineTo(x, y + 4);
      background.lineTo(x - 4, y);
      background.closePath();
      background.stroke();
    }
    background.strokeStyle = '#93a4b7';
    for (const point of state.patch?.pending_uv_mm ?? []) {
      background.beginPath();
      background.arc(...pixel(point), 2.5, 0, Math.PI * 2);
      background.stroke();
    }
    background.fillStyle = '#ffd289';
    for (const point of state.patch?.sparse_uv_mm ?? []) {
      const [x, y] = pixel(point);
      background.beginPath();
      background.arc(x, y, 2, 0, Math.PI * 2);
      background.fill();
    }
    background.fillStyle = '#b3c4d5';
    background.fillText('V · mm', 13, 22);
    background.fillText('U · mm', base.width - 70, base.height - 8);
  }

  function drawPoint(point, color, radius, targetPoint = false) {
    if (!point) return;
    const [x, y] = view.pixel(point);
    ctx.beginPath();
    ctx.arc(x, y, radius, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = '#101923';
    ctx.lineWidth = 2;
    ctx.stroke();
    if (targetPoint) {
      ctx.beginPath();
      ctx.arc(x, y, radius + 5, 0, Math.PI * 2);
      ctx.strokeStyle = color;
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }
  }

  function render() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(base, 0, 0);
    const actual = livePoint();
    const probe = state.active_probe_uv_mm;
    if (view) {
      drawPoint(actual, '#6ce5c7', 7);
      drawPoint(target, '#ffc389', 7, true);
      drawPoint(probe, '#fff178', 7, true);
    }
    get('current').textContent = format(actual);
    get('target').textContent = format(probe ?? target);
    const applied = state.applied;
    get('command').textContent = applied ? [
      `${applied.command_ticks.join(', ')} ticks`,
      applied.axis_speeds_ticks_s && `${applied.axis_speeds_ticks_s.join(', ')} ticks/s`,
    ].filter(Boolean).join(' · ') : '—';
    canvas.dataset.active = active();
    const label = get('state');
    label.dataset.active = active();
    label.textContent = operation ? '正在切换控制' : state.sparse_sampling ? '正在补充稀疏点' : collecting() ? '正在标定' :
      state.active || lease ? (lease ? '控制已启用' : '另一页面正在控制') :
      model ? (state.session ? '可查询 · 等待启用' : '可查询 · 串口未连接') : '等待静态采样';
    get('start').disabled = operation || collecting() || !state.ready || Boolean(lease);
    get('fields').disabled = operation || collecting() || !state.calibrate_ready || Boolean(lease);
    get('threshold-fields').disabled = operation || collecting() || state.active || Boolean(lease) || !thresholdInputs.size;
    get('sparse').disabled = !state.ready || !state.calibrate_ready;
    get('stop').disabled = operation || (!state.active && !lease && !collecting());
    const patch = state.patch;
    get('retry').hidden = !patch?.stalled;
    const counts = patch?.mode === 'automatic' && patch?.total != null ?
      `${patch.spacing_mm ?? 15} mm 网格 · 可查 ${patch.queryable}/${patch.total} · 确认不可达 ${patch.unreachable} · 尝试失败 ${patch.failed_uv_mm?.length ?? 0} · 待确认 ${patch.pending}` +
      (patch.interior ? `（含内部空洞 ${patch.interior} 点）` : '') +
      (patch.edge_skipped ? ` · 同侧边缘跳过 ${patch.edge_skipped}` : '') +
      (patch.sparse != null ? ` · 蓝区稀疏 ${patch.sparse}（黄点） · 内部空洞 ${patch.unresolved_holes}` : '') +
      ` · 新增 ${patch.added} · 替换 ${patch.replaced}` : patch?.added == null ? '' :
      `新增 ${patch.added} · 待采 ${patch.remaining} · 超行程 ${patch.skipped_range} · 未找平 ${patch.skipped_level}` +
      ((patch.skipped_duplicate || patch.skipped_covered) ?
        ` · 重复 ${patch.skipped_duplicate} · 落回旧范围 ${patch.skipped_covered ?? 0}` : '') +
      (patch.added_outside ? ` · 矩形外已保存 ${patch.added_outside}` : '');
    const progress = state.supplement_progress || (patch?.phase ? '已载入采样记录' : '');
    const ring = patch?.last_ring;
    const last = ring ? `第 ${ring.ring} 环 · ${ring.targets} 个目标 · 新增可查 ${ring.gained} · 预测裁剪 ${ring.clipped_predictions}` : '';
    get('patch').textContent = [progress, counts, last].filter(Boolean).join('。');
    const feedback = get('feedback');
    const timeouts = state.feedback_timeouts ?? [];
    feedback.textContent = [state.write_warning,
      timeouts.length ? `回读超时 ID ${timeouts.join('、')}，拖动控制继续下发` : ''].filter(Boolean).join(' · ');
    feedback.hidden = !feedback.textContent;
    const message = error || state.error || ((collecting() || patch) && state.supplement_error) ||
      state.model_error || '';
    const warning = get('error');
    warning.textContent = message;
    warning.hidden = !message;
  }

  function setLease(value) {
    if (lease === value) return;
    lease = value;
    queued = undefined;
    pointer = null;
    window.dispatchEvent(new CustomEvent('plane-control-mode', { detail: Boolean(lease) }));
  }

  async function refresh() {
    const previous = lease;
    const next = await request('plane');
    if (lease !== previous) return;
    state = next;
    if (!operation && lease && (!state.active || state.session !== lease.session)) setLease(null);
    const nextKey = JSON.stringify([next.model?.domain.coverage_version, next.model?.domain.coverage_thresholds,
      next.model?.capture_last_timestamp_us, next.model?.supplement_last_timestamp_us,
      next.model?.automatic_revision, next.patch_bounds_uv_mm, next.patch?.unreachable_uv_mm,
      next.patch?.failed_uv_mm, next.patch?.deferred_uv_mm, next.patch?.pending_uv_mm, next.patch?.sparse_uv_mm]);
    if (nextKey !== viewKey) {
      model = next.model;
      target = undefined;
      viewKey = nextKey;
      makeView();
    }
    const saved = state.automatic_settings ?? state.patch;
    loadThresholds(state.threshold_groups, state.sampling_thresholds);
    if (!boundsTouched && saved?.bounds_uv_mm) {
      saved.bounds_uv_mm.flat().forEach((value, i) => { boundsInputs[i].value = value; });
      get('optimize').checked = saved.optimize ?? false;
    }
    if (state.limits) {
      speed.min = state.limits.min;
      speed.max = state.limits.max;
    }
    render();
  }

  async function poll() {
    try {
      await refresh();
    } catch (exc) {
      error = exc.message;
      render();
    } finally {
      setTimeout(poll, lease || collecting() ? 220 : 600);
    }
  }

  async function flush() {
    if (sending) return;
    sending = true;
    try {
      while (queued && active() && speed.validity.valid) {
        const owner = lease;
        const uv = queued;
        queued = undefined;
        try {
          await request('plane/target', { ...owner, uv, speed: speed.valueAsNumber });
          if (lease === owner && !operation) error = '';
        } catch (exc) {
          if (lease === owner && !operation) error = exc.message;
          break;
        }
      }
    } finally {
      sending = false;
      render();
    }
  }

  function move(uv) {
    if (!active() || !view || !speed.validity.valid) return;
    target = queued = nearestPoint(uv);
    render();
    flush();
  }

  function pointFromEvent(event) {
    const box = canvas.getBoundingClientRect();
    return view.uv([(event.clientX - box.left) / box.width * canvas.width,
      (event.clientY - box.top) / box.height * canvas.height]);
  }

  canvas.addEventListener('pointerdown', (event) => {
    if (!active() || !view || pointer !== null || event.button !== 0) return;
    const uv = pointFromEvent(event);
    const click = view.pixel(uv);
    const anchor = verifiedPoints().find(({ uv_mm: point }) => {
      const [dx, dy] = difference(click, view.pixel(point));
      return Math.hypot(dx, dy) <= 5;
    });
    if (!inside(uv) && !anchor) return;
    pointer = event.pointerId;
    canvas.setPointerCapture(pointer);
    move(inside(uv) ? uv : anchor.uv_mm);
  });
  canvas.addEventListener('pointermove', (event) => {
    if (event.pointerId === pointer) move(pointFromEvent(event));
  });
  canvas.addEventListener('pointerup', (event) => {
    if (event.pointerId !== pointer) return;
    move(pointFromEvent(event));
    pointer = null;
  });
  const releasePointer = (event) => { if (event.pointerId === pointer) pointer = null; };
  canvas.addEventListener('pointercancel', releasePointer);
  canvas.addEventListener('lostpointercapture', releasePointer);
  canvas.addEventListener('keydown', (event) => {
    if (!active() || !target) return;
    const shifts = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowDown: [0, -1], ArrowUp: [0, 1] };
    const shift = shifts[event.key];
    if (!shift) return;
    event.preventDefault();
    move(target.map((value, i) => value + shift[i] * (event.shiftKey ? 10 : 2)));
  });

  get('start').onclick = async () => {
    if (operation || lease || !speed.reportValidity()) return;
    operation = true;
    error = '';
    render();
    const session = state.session;
    try {
      const result = await request('plane/start', { session });
      setLease({ session, token: result.token });
      const current = livePoint();
      target = current ? nearestPoint(current) : undefined;
      state.active = true;
      state.applied = null;
    } catch (exc) {
      error = exc.message;
    } finally {
      operation = false;
      render();
    }
  };

  get('stop').onclick = async () => {
    if (operation) return;
    operation = true;
    queued = undefined;
    pointer = null;
    error = '';
    render();
    try {
      if (collecting()) await request('spatial/stop', {});
      else await request('plane/stop', lease || { session: state.session });
      setLease(null);
      state.active = false;
      state.applied = null;
    } catch (exc) {
      error = exc.message;
    } finally {
      operation = false;
      render();
    }
  };
  calibration.addEventListener('input', () => { boundsTouched = true; });
  thresholdForm.addEventListener('input', () => {
    thresholdsTouched = true;
    get('threshold-status').textContent = '';
  });
  thresholdForm.onsubmit = async (event) => {
    event.preventDefault();
    try {
      const values = thresholdValues();
      operation = true;
      render();
      const saved = await request('plane/settings', {thresholds: values});
      thresholdsTouched = false;
      loadThresholds(state.threshold_groups, saved.thresholds);
      get('threshold-status').textContent = '采样门限已保存';
    } catch (exc) {
      get('threshold-status').textContent = exc.message;
    } finally {
      operation = false;
      render();
    }
  };
  calibration.onsubmit = async (event) => {
    event.preventDefault();
    const sparse = event.submitter === get('sparse');
    if (operation || lease || !state.calibrate_ready || (sparse && !state.ready)) return;
    const [u0, u1, v0, v1] = boundsInputs.map((input) => input.valueAsNumber);
    try {
      const thresholds = thresholdValues();
      operation = true;
      error = '';
      render();
      await request(sparse ? 'plane/sparse' : 'plane/calibrate', { session: state.session, bounds_uv_mm: [[u0, u1], [v0, v1]],
        thresholds, optimize: get('optimize').checked, retry_stalled: event.submitter === get('retry') });
      thresholdsTouched = false;
      state.calibrating = !sparse;
      state.sparse_sampling = sparse;
      state.patch = undefined;
      state.supplement_progress = sparse ? '正在准备稀疏区补点' : '正在准备二维标定';
      state.supplement_error = '';
    } catch (exc) {
      error = exc.message;
    } finally {
      operation = false;
      render();
    }
  };
  speed.onchange = () => {
    if (active() && target && state.applied) move(target);
  };
  window.addEventListener('static-live-position', (event) => {
    latestPosition = event.detail;
    render();
  });
  window.addEventListener('arm-state-updated', event => {
    const epoch = event.detail?.workflow?.epoch;
    if (epoch && epoch !== settingsEpoch) {
      if (settingsEpoch !== undefined) {
        thresholdsTouched = boundsTouched = false;
        get('threshold-status').textContent = '';
      }
      settingsEpoch = epoch;
    }
  });
  window.addEventListener('pagehide', () => {
    if (lease) navigator.sendBeacon('api/plane/stop', new Blob([JSON.stringify(lease)], { type: 'application/json' }));
  });
  poll();
})();

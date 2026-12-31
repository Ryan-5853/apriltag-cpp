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
  const tabs = [...document.querySelectorAll('.plane-tabs button')];
  function selectView(id) {
    for (const tab of tabs) {
      const panel = document.getElementById(tab.getAttribute('aria-controls'));
      panel.hidden = panel.id !== id;
      tab.setAttribute('aria-pressed', String(!panel.hidden));
    }
  }
  for (const tab of tabs) tab.onclick = () => selectView(tab.getAttribute('aria-controls'));
  get('edit-link').onclick = () => selectView(get('area').id);
  const boundsInputs = [...get('area').querySelectorAll('input[type=number]')];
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

  const editor = get('editor');
  const pen = editor.getContext('2d');
  let regions = [], drag, scale = 1, center = [0, 0], loaded;
  const toPixel = ([u,v]) => [300+(u-center[0])*scale, 210-(v-center[1])*scale];
  const rectangle = (a,b) => a.map((v,i) => [Math.min(v,b[i]), Math.max(v,b[i])]);
  const inputRect = () => {
    const [a,b,c,d] = boundsInputs.map(el => el.valueAsNumber);
    return [[a,b],[c,d]];
  };
  const selection = () => regions.length ? regions : [inputRect()];
  function redraw(draft) {
    pen.clearRect(0,0,600,420);
    pen.font = '16px system-ui';
    const step = [1,2,5,10,20,50,100,200,500,1000,2000,5000].find(n => n*scale >= 65) || 5000;
    for (let axis=0;axis<2;axis++) {
      for (let n=-6;n<=6;n++) {
        const value = (Math.round(center[axis]/step)+n)*step;
        const x = toPixel([value,value])[axis];
        pen.fillStyle = value ? '#26394a' : '#507387';
        if (axis) pen.fillRect(0,x,600,1); else pen.fillRect(x,0,1,420);
        pen.fillStyle = '#afc5d6';
        if (axis ? x > 20 && x < 396 : x > 0 && x+pen.measureText(value).width < 595) {
          pen.fillText(value, axis ? 5 : x+3, axis ? x-4 : 415);
        }
      }
    }
    pen.fillStyle = '#85baca';
    for (const point of model?.points_uv_mm ?? []) pen.fillRect(...toPixel(point),3,3);
    for (const [[l,r],[b,t]] of [...regions, ...(draft ? [draft] : [])]) {
      const [x,y] = toPixel([l,t]);
      pen.fillStyle = '#40d6b62b';
      pen.strokeStyle = '#56e5c5';
      pen.fillRect(x,y,(r-l)*scale,(t-b)*scale);
      pen.strokeRect(x,y,(r-l)*scale,(t-b)*scale);
    }
  }
  function regionList(fit=false) {
    if (boundsTouched) get('area-status').textContent = '区域已修改，尚未保存';
    if (fit && regions.length) {
      const ranges = [0,1].map(i => regions.flatMap(r => r[i]));
      center = ranges.map(a => (Math.min(...a)+Math.max(...a))/2);
      scale = Math.min(...ranges.map((a,i) => (i ? 340 : 505)/Math.max(1,Math.max(...a)-Math.min(...a))));
    }
    get('region-count').textContent = '区域列表 · '+regions.length;
    get('edit-link').textContent = (regions.length ? regions.length+' 个矩形' : '输入框范围')+'　编辑区域 ›';
    get('regions').replaceChildren(...regions.map((rect,i) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.textContent = (i+1)+'　U '+rect[0].join('…')+'　V '+rect[1].join('…');
      button.title = '移除此矩形';
      button.setAttribute('aria-label', '移除矩形 '+button.textContent);
      button.onclick = () => { boundsTouched=true; regions.splice(i,1); regionList(); };
      return button;
    }));
    redraw();
  }
  function addRegion(rect) {
    if (!rect.every(([a,b]) => a<b && a>=-10000 && b<=10000)) {
      get('area-status').textContent='请设置有效的矩形上下限'; return;
    }
    boundsTouched=true;
    regions.push(rect);
    regionList();
  }
  const cursor = e => {
    const r = editor.getBoundingClientRect();
    return [Math.round(center[0]+((e.clientX-r.left)*600/r.width-300)/scale),
            Math.round(center[1]-((e.clientY-r.top)*420/r.height-210)/scale)];
  };
  editor.onpointerdown = e => {
    if (get('fields').disabled) return;
    editor.setPointerCapture(e.pointerId); drag=cursor(e);
  };
  editor.onpointermove = e => {
    get('coords').textContent='U, V  '+format(cursor(e));
    if (drag) redraw(rectangle(drag,cursor(e)));
  };
  editor.onpointerup = e => {
    if (drag) addRegion(rectangle(drag,cursor(e)));
    drag=null; redraw();
  };
  editor.onpointercancel = () => { drag=null; redraw(); };
  get('add').onclick = () => {addRegion(inputRect()); regionList(true);};
  get('clear').onclick = () => {boundsTouched=true; regions=[]; regionList();};
  get('zoom-in').onclick = () => {scale=Math.min(100,scale*1.5); redraw();};
  get('zoom-out').onclick = () => {scale=Math.max(.01,scale/1.5); redraw();};
  get('save-area').onclick = async () => {
    try {
      await request('plane/settings',{regions:selection(),thresholds:thresholdValues(),optimize:get('optimize').checked});
      get('area-status').textContent='目标区域已保存';
      boundsTouched=false; loaded=null;
    } catch(exc) {get('area-status').textContent=exc.message;}
  };
  function showReport(patch) {
    const d = model?.report, v = patch?.validation;
    const lines = [];
    const num = n => Number(n).toFixed(2);
    if (v?.attempted) {
      lines.push('随机验证 · 有效 '+v.valid+' / '+v.attempted);
      if (v.valid) lines.push('RMS '+num(v.rms_mm)+' · 最大 '+num(v.max_mm)+' · P95 '+num(v.p95_mm)+' mm',
        '最大误差目标 '+format(v.worst_target),'实测 '+format(v.worst_actual));
    }
    if (d) {
      lines.push('拟合样本 '+d.samples+' · 支撑面积 '+num(d.area_mm2)+' mm²',
        '平面残差 RMS / 最大 '+num(d.plane_rms_mm)+' / '+num(d.plane_max_mm)+' mm',
        '肩肘腕留一 RMSE（ticks） '+d.joint_rmse_ticks.map(num).join(' / '),
        '最近邻 P50 / P95 / 最大（mm） '+d.nearest_p50_p95_max_mm.map(num).join(' / '),
        '局部秩不足 '+d.rank_deficient);
      for (const [title,rows] of [['局部线性留一残差（ticks）',d.nonlinearity_ticks],
                                 ['与邻域中位梯度差（ticks/mm）',d.gradient_jump_ticks_per_mm]]) {
        lines.push('',title);
        rows.forEach(r => lines.push(format(r.uv_mm)+'  ·  '+num(r.value)));
      }
    }
    const report = get('report');
    const signature = lines.join('\n');
    if (report.dataset.signature === signature) return;
    report.dataset.signature = signature;
    report.replaceChildren();
    if (!lines.length) { report.textContent = '完成初采并拟合后显示报告。'; return; }
    let group;
    for (const line of lines) {
      if (!line) { group = null; continue; }
      if (!group) {
        group = document.createElement('section');
        report.append(group);
      }
      const row = document.createElement(group.childElementCount ? 'div' : 'h3');
      row.textContent = line;
      group.append(row);
    }
  }
  regionList();

  function loadThresholds(groups, values) {
    if (!groups || !values) return;
    if (!thresholdInputs.size) {
      for (const [title, entries] of Object.entries(groups)) {
        if (title === '限位证据与边缘跳过') continue;
        const group = document.createElement('details');
        group.open = title === '停稳与水平';
        const summary = document.createElement('summary');
        summary.textContent = title;
        const fields = document.createElement('div');
        fields.className = 'sampling-options';
        for (const [key, spec] of Object.entries(entries)) {
          if (['command_ticks','fixed_ticks','probes','probe_delta_ticks','correction_ticks','separation_mm'].includes(key)) continue;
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
        selectView(get('thresholds').id);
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
    const [[rectLeft, rectRight], [rectBottom, rectTop]] = state.automatic_settings?.bounds_uv_mm ?? state.patch?.bounds_uv_mm ?? model.domain.bounds_uv_mm;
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
      if (x < base.width - 112) background.fillText(u, x - 13, base.height - 8);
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
    for (const [[uMin,uMax],[vMin,vMax]] of state.automatic_settings?.regions ?? state.patch?.regions ?? [state.patch_bounds_uv_mm]) {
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
    for (const [type,letter,color] of [['command','C','#ff8585'],['level','L','#deacff'],['boundary','B','#ffbb6e']]) {
      background.fillStyle = color;
      for (const point of state.patch?.categories?.[type] ?? []) background.fillText(letter,...pixel(point));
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
    background.fillStyle = '#66e0b5';
    for (const p of state.patch?.validation_points ?? []) background.fillRect(...pixel(p),4,4);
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

  let registering = false;
  function registrationView() {
    const reg = state.registration;
    if (!reg) return;
    const n = reg.uv.length;
    const disabled = registering || reg.busy || operation || collecting() || (state.active && !lease);
    const cap = get('reg-capture');
    cap.disabled = disabled || !lease || !state.applied || n >= 7 || Boolean(pointer != null || queued || sending);
    cap.textContent = reg.busy ? '采集中，请保持静止' : n < 5 ? '采集拟合点 ' + (n+1) + '/5' :
      n < 7 ? '采集验证点 ' + (n-4) + '/2' : '七点已采集';
    get('reg-undo').disabled = get('reg-reset').disabled = disabled || !n;
    get('reg-apply').disabled = disabled || state.active || !state.session || !reg.report?.passed;
    get('reg-restore').disabled = disabled || state.active || !state.session || !reg.can_restore || Boolean(n);
    const msg = [reg.saved ? '当前使用多点对齐' : '当前使用原对齐', '本轮 ' + n + '/7'];
    if (view) reg.uv.forEach((point, i) => {
      const [x, y] = view.pixel(point);
      drawPoint(point, i < 5 ? '#c8b5ff' : '#ffdf82', 11);
      ctx.save();
      ctx.font = 'bold 15px sans-serif';
      ctx.fillStyle = '#101923';
      ctx.textAlign = 'center';
      ctx.fillText(String(i+1),x,y+5);
      ctx.restore();
    });
    const report = reg.report ?? (!n ? reg.saved : null);
    if (report) {
      msg.push('拟合 RMS ' + report.rms_mm.toFixed(1) + ' mm', '旋转 ' + report.rotation_deg.toFixed(1) + '°');
      if (report.errors_mm.length > 5) msg.push('验证最大误差 ' + report.check_mm.toFixed(1) + ' mm');
      msg.push('各点误差（mm）' + report.errors_mm.map(x=>x.toFixed(1)).join(' / '));
      if (reg.report?.passed) msg.push(state.active ? '验证通过，请先点「停止并保持」' : '验证通过，可应用对齐');
    }
    if (reg.report) msg.push('要求 RMS ≤ 5 mm，各点 ≤ 8 mm，姿态偏差 ≤ 6°（实测 ' + report.angle_deg.toFixed(1) + '°）');
    get('reg-status').textContent = msg.join(' · ');
    get('reg-warning').textContent = reg.error;
    get('reg-warning').hidden = !reg.error;
  }
  for (const op of ['capture','undo','reset','apply','restore']) {
    get('reg-' + op).onclick = async () => {
      if (registering || !state.registration) return;
      if (op === 'apply' && !confirm('保存本轮坐标变换和水平参考？保留二维模型，可恢复上次对齐。')) return;
      if (op === 'restore' && !confirm('恢复上次变换和水平参考？当前对齐将被替换。')) return;
      if (op === 'reset' && !confirm('清空本轮采点？已保存的对齐不会改变。')) return;
      registering = true;
      error = '';
      render();
      try {
        state.registration = await request('plane/register', {
          session:state.session, ...lease, op, revision:state.registration.revision
        });
        await refresh();
      } catch (exc) {
        error = exc.message;
      } finally {
        registering = false;
        render();
      }
    };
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
    registrationView();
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
    label.textContent = operation ? '正在切换控制' : state.patch?.phase === 'validate' ? '随机验证中' : state.sparse_sampling ? '正在补充稀疏点' : collecting() ? '正在标定' :
      state.active || lease ? (lease ? '控制已启用' : '另一页面正在控制') :
      model ? (state.session ? '可查询 · 等待启用' : '可查询 · 串口未连接') : '等待静态采样';
    get('start').disabled = operation || collecting() || !state.ready || Boolean(lease);
    get('fields').disabled = operation || collecting() || state.active || Boolean(lease);
    calibration.querySelector('button.primary').disabled = !state.calibrate_ready;
    get('area-fields').disabled = get('fields').disabled;
    get('threshold-fields').disabled = operation || collecting() || state.active || Boolean(lease) || !thresholdInputs.size;
    get('sparse').disabled = !state.ready || !state.calibrate_ready;
    get('stop').disabled = operation || (!state.active && !lease && !collecting());
    const patch = state.patch;
    get('validate').disabled = get('sparse').disabled;
    showReport(patch);
    const counts = patch?.postprocess ? (patch.validation?.attempted ? '验证有效 '+patch.validation.valid+' / '+patch.validation.attempted :
      '累计新增 '+patch.added+' · 待补采 '+(patch.sparse_uv_mm?.length ?? 0)) : patch?.mode === 'automatic' && patch?.total != null ?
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
    const cats = patch?.categories;
    const breakdown = cats ? '第 '+patch.ring+' 环 · 指令越界 '+cats.command.length+' · 水平不可达 '+cats.level.length+
      ' · 边界受阻 '+cats.boundary.length+' · 疑似 '+cats.suspect.length+' · 干涉跳过 '+cats.interference.length : '';
    const ring = patch?.last_ring;
    const last = ring ? `第 ${ring.ring} 环 · ${ring.targets} 个目标 · 新增可查 ${ring.gained} · 预测裁剪 ${ring.clipped_predictions}` : '';
    get('patch').textContent = [progress, counts, breakdown, last].filter(Boolean).join('。');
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
      next.model?.automatic_revision, next.patch_bounds_uv_mm, next.automatic_settings?.regions, next.patch?.categories, next.patch?.validation_points, next.patch?.unreachable_uv_mm,
      next.patch?.failed_uv_mm, next.patch?.deferred_uv_mm, next.patch?.pending_uv_mm, next.patch?.sparse_uv_mm]);
    if (nextKey !== viewKey) {
      model = next.model;
      target = undefined;
      viewKey = nextKey;
      makeView(); redraw();
    }
    const saved = state.automatic_settings ?? state.patch;
    loadThresholds(state.threshold_groups, state.sampling_thresholds);
    if (!boundsTouched && loaded !== JSON.stringify(saved?.regions ?? saved?.bounds_uv_mm)) {
      loaded = JSON.stringify(saved?.regions ?? saved?.bounds_uv_mm);
      regions = structuredClone(saved?.regions ?? (saved?.bounds_uv_mm ? [saved.bounds_uv_mm] : []));
      regionList(true);
    }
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
  for (const form of [calibration, get('area')]) {
    form.addEventListener('input', () => { boundsTouched = true; get('area-status').textContent=''; });
  }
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
    const validate = event.submitter === get('validate');
    const sparse = validate || event.submitter === get('sparse');
    if (operation || lease || !state.calibrate_ready || (sparse && !state.ready)) return;
    try {
      if (!regions.length && !inputRect().every(([a,b]) => a < b && a >= -10000 && b <= 10000)) {
        selectView(get('area').id);
        throw new Error('请设置有效的矩形上下限');
      }
      const thresholds = thresholdValues();
      operation = true;
      error = '';
      render();
      await request(sparse ? 'plane/sparse' : 'plane/calibrate', { session: state.session, regions: selection(), validate,
        manual_end: get('manual-end').checked, thresholds, optimize: get('optimize').checked });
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

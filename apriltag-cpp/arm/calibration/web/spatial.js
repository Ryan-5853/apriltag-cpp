'use strict';

(() => {
  const get = (id) => document.getElementById(id);
  const labels = ['肩部', '肘部', '腕俯仰'];
  const rows = labels.map((label, index) => {
    const row = get('space-limits').insertRow();
    const heading = document.createElement('th');
    heading.scope = 'row';
    heading.textContent = `ID ${index + 2} · ${label}`;
    const hint = heading.appendChild(document.createElement('small'));
    row.append(heading);
    const inputs = ['下限', '上限'].map((name) => {
      const input = row.insertCell().appendChild(document.createElement('input'));
      input.type = 'number';
      input.min = '0';
      input.max = '1';
      input.step = 'any';
      input.required = true;
      input.setAttribute('aria-label', `${label}${name}`);
      return input;
    });
    const count = row.insertCell().appendChild(document.createElement('input'));
    count.type = 'number';
    count.min = index === 2 ? '0' : '1';
    count.step = '1';
    count.required = true;
    count.setAttribute('aria-label', `${label}${index === 2 ? '每侧' : ''}采样点数`);
    return { hint, inputs, count };
  });
  const options = {
    wrist_half_span: get('wrist-half-span'),
    horizontal_tolerance_deg: get('horizontal-tolerance'),
  };
  const defaults = Object.fromEntries(Object.entries(options).map(([key, input]) => [key, input.value]));
  const tickInputs = [...get('lookup-form').querySelectorAll('input')];
  const homeInputs = [...get('home-fields').querySelectorAll('input')];
  const homeValues = () => homeInputs.map(input => input.valueAsNumber);
  const fillHome = ticks => homeInputs.forEach((input, i) => { input.value = ticks?.[i] ?? ''; });
  let displayedHome;
  const canvas = get('workspace-plot');
  const ctx = canvas.getContext('2d');
  let spatial;
  let armSnapshot;
  let live = {};
  let lastSettings;
  let error;
  let pending = false;
  let lookup;
  let lastTimestamp;
  let lastFrameAt = 0;
  let lastRefresh = 0;
  let draggingControl = false;
  const fmt = (values, digits = 1) => values.map((n) => n.toFixed(digits)).join(', ');
  const settingsValues = () => ({
    ranges: rows.map(({ inputs }) => inputs.map((input) => input.valueAsNumber)),
    counts: rows.map(({ count }) => count.valueAsNumber),
    ...Object.fromEntries(Object.entries(options).map(([key, input]) => [key, input.valueAsNumber])),
  });
  const normalized = (ticks, record) =>
    (ticks - record.left.ticks) / (record.right.ticks - record.left.ticks);

  function draw() {
    const plane = get('plane').value;
    const axes = [...plane].map((letter) => 'XYZ'.indexOf(letter));
    const samples = (spatial?.samples ?? []).map((sample) => sample.position);
    const zero = [0, 0, 0];
    const current = live.pose?.position;
    const points = samples.concat([current, lookup?.position].filter(Boolean));
    const extent = points.reduce((max, point) =>
      Math.max(max, Math.abs(point[axes[0]]), Math.abs(point[axes[1]])), 25);
    const interval = extent <= 50 ? 10 : extent <= 120 ? 25 : extent <= 300 ? 50 : 100;
    const bound = Math.ceil(extent / interval) * interval;
    const { width, height } = canvas;
    const scale = (height - 46) / (2 * bound);
    const pixel = (point) => [width / 2 + point[axes[0]] * scale, height / 2 - point[axes[1]] * scale];
    ctx.clearRect(0, 0, width, height);
    ctx.font = '13px system-ui, sans-serif';
    for (let grid = -bound; grid <= bound; grid += interval) {
      const x = width / 2 + grid * scale;
      const y = height / 2 - grid * scale;
      ctx.beginPath();
      ctx.strokeStyle = grid ? '#29384b' : '#637a94';
      ctx.moveTo(x, 13);
      ctx.lineTo(x, height - 15);
      ctx.moveTo(width / 2 - bound * scale, y);
      ctx.lineTo(width / 2 + bound * scale, y);
      ctx.stroke();
      if (grid) {
        ctx.fillStyle = '#a4b3c4';
        ctx.fillText(grid, x - 12, height / 2 + 17);
        ctx.fillText(grid, width / 2 + 5, y - 4);
      }
    }
    ctx.fillStyle = '#d0deec';
    ctx.fillText(`+${plane[0]} · mm`, width / 2 + bound * scale + 11, height / 2 + 4);
    ctx.fillText(`+${plane[1]}`, width / 2 + 32, 16);
    function dot(point, color, radius) {
      if (!point) return;
      ctx.beginPath();
      ctx.arc(...pixel(point), radius, 0, Math.PI * 2);
      ctx.fillStyle = color;
      ctx.fill();
    }
    for (const point of samples) dot(point, '#83abde', 4);
    dot(zero, '#eaf1f8', 4);
    dot(current, '#6ce5c7', 6);
    dot(lookup?.position, '#ffc389', 6);
  }

  function render() {
    if (!spatial) return;
    const origin = spatial.origin;
    const armed = Boolean(armSnapshot?.session && !armSnapshot.draft &&
      armSnapshot.joints.every((joint) => joint.compatible));
    const working = Boolean(spatial.job);
    const tracking = live.pose && performance.now() - lastFrameAt < 1700;
    const validLive = tracking && live.pose.position;
    const disabled = pending || working || armSnapshot?.spatial_busy || !armed;
    for (const id of ['static-manual-end','plane-control-manual-end','yaw-manual-end','vision-manual-end']) {
      const field = get(id);
      field.closest('label').hidden = Boolean(spatial.end_home);
      if (spatial.end_home) field.checked = true;
      let note = get(id + '-home');
      if (!note) {
        note = document.createElement('p');
        note.id = id + '-home';
        field.closest('label').after(note);
      }
      note.hidden = !spatial.end_home;
      if (spatial.end_home) note.textContent = `统一末端原点 · ID 5 腕旋转 ${spatial.end_home[0]} / ID 6 夹爪 ${spatial.end_home[1]} ticks`;
    }
    get('static-end-help').hidden = Boolean(spatial.end_home);
    get('static-manual-end').disabled = pending || working || Boolean(armSnapshot?.spatial_busy);
    if (spatial.end_ticks && !get('static-manual-end').dataset.touched) {
      get('static-manual-end').checked = get('plane-control-manual-end').checked = true;
    }
    const settings = spatial.settings;
    const encoded = JSON.stringify([origin?.timestamp_us, settings]);
    rows.forEach(({ hint, inputs, count }, index) => {
      const record = armSnapshot?.joints[index + 1]?.calibration;
      hint.textContent = record && origin ?
        `回零 ≈ ${normalized(spatial.home_ticks[index + 1], record).toFixed(4)}` : '';
      if (encoded !== lastSettings) {
        inputs.forEach((input, side) => { input.value = settings?.ranges[index][side] ?? ''; });
        count.value = settings?.counts[index] ?? '';
      }
    });
    if (encoded !== lastSettings) {
      Object.entries(options).forEach(([key, input]) => { input.value = settings?.[key] ?? defaults[key]; });
    }
    lastSettings = encoded;
    const saved = JSON.stringify(settingsValues()) === JSON.stringify(settings);
    get('sampling-fields').disabled = disabled || !origin;
    get('capture-origin').disabled = disabled || Boolean(spatial.mocap_origin?.multipoint);
    get('marker-changed').disabled = disabled || !origin;
    get('capture-origin').textContent = spatial.mocap_origin?.multipoint ? '多点对齐已启用' :
      origin ? '重新采集动捕原点' : '采集当前位置为原点';
    get('capture-level').disabled = disabled || !origin;
    const homeKey = JSON.stringify([origin?.timestamp_us, spatial.home_ticks]);
    if (displayedHome !== homeKey) {
      fillHome(spatial.home_ticks);
      displayedHome = homeKey;
    }
    homeInputs.forEach((input, i) => {
      const record = armSnapshot?.joints[i].calibration;
      if (!record) return;
      input.min = Math.min(record.left.ticks, record.right.ticks);
      input.max = Math.max(record.left.ticks, record.right.ticks);
      input.title = `${input.min}–${input.max} ticks`;
    });
    const dirtyHome = origin && homeValues().some((v,i) => v !== spatial.home_ticks[i]);
    get('home-fields').disabled = disabled || !origin;
    get('home-read').disabled = !armSnapshot?.joints.every(j => Number.isInteger(j.ticks));
    get('save-home').disabled = !dirtyHome && Boolean(spatial.end_home);
    get('home-info').textContent = !origin ? '采集初始原点后可编辑。' : dirtyHome ?
      '关节原点尚未保存。保存不会移动机械臂。' :
      '保存后，强制回原点使用六轴数值，后续标定统一保持 ID 5、6。保存不移动机械臂，不改写动捕参考系。';
    get('return-origin').disabled = disabled || !origin || dirtyHome;
    get('clear-spatial').disabled = pending || working || armSnapshot?.spatial_busy || !origin;
    get('space-stop').disabled = !working;
    get('save-limits').disabled = saved;
    get('collect-poses').disabled = disabled || !saved || !validLive || !spatial.level || spatial.complete;
    get('collect-poses').textContent = spatial.complete ? '采样已完成' :
      (spatial.samples.length ? '继续静态采样' : '开始静态采样');
    get('lookup-pose').disabled = pending || !spatial.complete || !tickInputs.every((input) => input.validity.valid);
    const joints = armSnapshot?.joints.slice(1, 4);
    get('use-readback').disabled = !joints?.every((joint) => joint.ticks != null);
    get('origin-info').textContent = origin ?
      `动捕原点 (${fmt((spatial.mocap_origin ?? origin).position)}) mm` +
      (spatial.mocap_origin?.alignment_deg != null ? ` · 旋转补偿 ${spatial.mocap_origin.alignment_deg.toFixed(3)}°` : '') +
      (spatial.end_ticks && !spatial.end_home ? ` · 平面采样 ID 5 / 6 (${spatial.end_ticks.join(', ')}) ticks` : '') :
      '等待采集原点';
    get('level-info').textContent = spatial.level ? ' 已采集。' : ' 待采集。';
    get('tracking').textContent = armSnapshot?.simulator ? '模拟动捕' :
      `${spatial.tracker} · ${tracking ? '实时' : live.waiting ? '等待动捕恢复' : '等待动捕'}`;
    const tilt = live.pose?.pitch_deg == null ? '' :
      ` · 俯仰 ${live.pose.pitch_deg.toFixed(2)}° · 总倾角 ${live.pose.tilt_deg.toFixed(2)}°（仅记录）`;
    get('live-pose').textContent = validLive ?
      `XYZ (${fmt(live.pose.position)}) mm · 相对四元数 (${fmt(live.pose.quaternion, 3)})${tilt}` : '暂无有效的相对位姿';
    get('space-progress').textContent = [spatial.progress,
      settings ? `已保存 ${spatial.samples.length} / ${spatial.total} 个样本` : ''].filter(Boolean).join(' · ');
    const warning = get('space-error');
    warning.textContent = error || spatial.error || live.error || '';
    warning.hidden = !warning.textContent;
    get('lookup-result').textContent = lookup && spatial.complete ?
      `XYZ (${fmt(lookup.position)}) mm · 相对四元数 (${fmt(lookup.quaternion, 3)})` : '';
    draw();
  }

  async function refresh() {
    [spatial, armSnapshot] = await Promise.all([request('spatial'), request('state')]);
    lastRefresh = performance.now();
    render();
  }

  async function send(action, payload = {}) {
    if (pending && action !== 'stop') return;
    pending = true;
    error = '';
    if (['clear', 'limits'].includes(action)) lookup = null;
    render();
    try {
      const manual = action === 'home' && spatial.end_home ? false : get('static-manual-end').checked;
      await request(`spatial/${action}`, { ...payload, manual_end: manual, session: armSnapshot?.session });
      await refresh();
    } catch (exc) {
      error = exc.message;
    } finally {
      pending = false;
      render();
    }
  }

  async function pollSpatial() {
    try {
      if (!pending && performance.now() - lastRefresh >= 450) await refresh();
      live = await request('spatial/live');
      if (live.pose?.timestamp_us !== lastTimestamp) {
        lastTimestamp = live.pose?.timestamp_us;
        lastFrameAt = performance.now();
      }
      const current = performance.now() - lastFrameAt < 1200 ? live.pose?.position : null;
      window.dispatchEvent(new CustomEvent('static-live-position', { detail: current ?? null }));
      render();
    } catch (exc) {
      error = exc.message;
      live = {};
      window.dispatchEvent(new CustomEvent('static-live-position', { detail: null }));
      render();
    } finally {
      setTimeout(pollSpatial, draggingControl ? 90 : 550);
    }
  }

  for (const id of ['static-manual-end', 'plane-control-manual-end']) {
    get(id).onchange = () => {
      get('static-manual-end').dataset.touched = '1';
      for (const field of ['static-manual-end','plane-control-manual-end','yaw-manual-end','vision-manual-end']) {
        get(field).checked = get(id).checked;
      }
      get('vision-manual-end').dispatchEvent(new Event('change'));
    };
  }
  get('capture-origin').onclick = () => {
    const marker = get('marker-changed');
    send('origin', {marker_changed: !marker.disabled && marker.checked});
    marker.checked = false;
  };
  get('capture-level').onclick = () => send('level');
  get('home-form').oninput = render;
  get('home-form').onsubmit = event => {
    event.preventDefault();
    send('save-home', {ticks: homeValues()});
  };
  get('home-read').onclick = () => {
    fillHome(armSnapshot.joints.map(j => j.ticks));
    render();
  };
  get('home-reset').onclick = () => {
    const {ticks, fixed_ticks: fixed} = spatial.origin;
    fillHome([fixed[0], ...ticks, ...fixed.slice(1)]);
    render();
  };
  get('return-origin').onclick = () => {
    const keep = !spatial.end_home && get('static-manual-end').checked;
    const axes = keep ? '前四轴' : '六轴';
    const ticks = spatial.home_ticks;
    const targets = ticks.slice(0, keep ? 4 : 6);
    if (window.confirm(`将下发${axes}原点位置 ${targets.join(' / ')} ticks。确认运动路径无障碍后开始？`)) send('home', {ticks});
  };
  get('clear-spatial').onclick = () => {
    if (window.confirm('清除静态标定原点、采样参数和样本？')) {
      send('clear', { confirmed: true });
    }
  };
  get('space-stop').onclick = () => send('stop');
  get('limits-form').onsubmit = (event) => {
    event.preventDefault();
    if (!spatial.samples.length || window.confirm('保存新参数将清除本轮已采样点，是否继续？')) {
      send('limits', settingsValues());
    }
  };
  get('limits-form').oninput = render;
  get('collect-poses').onclick = () => {
    if (window.confirm(`程序将探测腕俯仰方向，并按设定采集 ${spatial.total} 个静态点。`)) send('collect');
  };
  get('lookup-form').onsubmit = async (event) => {
    event.preventDefault();
    if (pending) return;
    pending = true;
    error = '';
    lookup = null;
    render();
    try {
      lookup = await request('spatial/lookup', { ticks: tickInputs.map((input) => input.valueAsNumber) });
    } catch (exc) {
      error = exc.message;
    } finally {
      pending = false;
      render();
    }
  };
  get('lookup-form').oninput = () => {
    lookup = null;
    render();
  };
  get('use-readback').onclick = () => {
    armSnapshot.joints.slice(1, 4).forEach((joint, index) => { tickInputs[index].value = joint.ticks; });
    lookup = null;
    render();
  };
  get('plane').onchange = draw;
  window.addEventListener('plane-control-mode', (event) => { draggingControl = event.detail; });
  pollSpatial();
})();

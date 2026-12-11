(() => {
  const get = id => document.getElementById(id);
  const panel = get('loopTracking');
  const workspacePanel = get('panel-control');
  const source = get('traceSource');
  const span = get('traceWindow');
  const seek = get('traceSeek');
  const playback = get('tracePlayback');
  const markOffboard = get('traceMarkOffboard');
  const flightMode = get('traceFlightMode');
  const status = get('traceStatus');
  const plots = get('tracePlots');
  const color = ['#7adcff', '#ffb578', '#9ee7ad', '#cdadff', '#f492bd', '#f4db83', '#7fe2d5', '#a5b7ff'];
  const xyz = ['X', 'Y', 'Z'];
  const rpy = ['Roll', 'Pitch', 'Yaw'];
  const number = value => Number.isFinite(value) ? value : NaN;
  const angleError = value => ((value + 180) % 360 + 360) % 360 - 180;
  const vector = (name, unit, path, options = {}) => ({name, unit, path, axes: xyz, ...options});
  const scalar = (name, unit, path, options = {}) => ({name, unit, path, ...options});
  const flag = (name, path) => scalar(name, '状态', path, {read: s => typeof s[path] === 'boolean' ? +s[path] : NaN});
  const feedback = {when: s => s.valid !== false && !s.holding};
  const output = {when: s => s.active !== false};
  const closedLoop = {when: s => s.active !== false && s.valid !== false && !s.holding};
  const attitude = {axes: rpy, angular: true};
  const measuredAngle = (s, i) => s.px4_attitude_valid === false ? NaN :
    s.px4_attitude_rpy_deg?.[i] ?? (i === 2 ? s.px4_yaw_deg : NaN);
  function pid(unit, path, rawName, limitedName, scale = 1) {
    return [['P 项', 'p'], ['I 项（参与本次合成）', 'i'], ['D 项', 'd'], [rawName, 'raw'], [limitedName, 'limited']]
      .map(([name, key]) => vector(name, unit, key, {scale, read: (s, i) => s.tracking?.[path]?.[key]?.[i]}));
  }
  const catalog = [
    ['位置环', [
      vector('位置目标', 'mm', 'target_pad_mm', {defaultAxis: 0}),
      vector('视觉位置', 'mm', 'cg_pad_mm', {...feedback, defaultAxis: 0}),
      vector('位置误差', 'mm', 'error_mm', feedback),
      vector('Tag 位置', 'mm', 'tag_pad_mm', feedback),
      ...pid('mm/s', 'position_pid_m_s', '限速前速度指令', '限速后、斜率限制前速度指令', 1000),
    ]],
    ['速度环', [
      vector('速度目标', 'mm/s', 'velocity_target_pad_m_s', {...output, scale: 1000, defaultAxis: 0}),
      vector('视觉速度', 'mm/s', 'velocity_measured_pad_m_s', {...closedLoop, scale: 1000, defaultAxis: 0}),
      vector('速度误差', 'mm/s', 'velocity_error', {...closedLoop, scale: 1000,
        read: (s, i) => number(s.velocity_target_pad_m_s?.[i]) - number(s.velocity_measured_pad_m_s?.[i])}),
      ...pid('m/s²', 'velocity_pid_m_s2', '幅值限制前加速度', '幅值限制后、变化率限制前加速度'),
      vector('最终加速度指令', 'm/s²', 'acceleration_target_pad_m_s2', output),
      vector('滤波后的视觉加速度估计', 'm/s²', 'acceleration_estimate_pad_m_s2',
        {read: (s, i) => s.tracking?.acceleration_estimate_pad_m_s2?.[i]}),
    ]],
    ['姿态环', [
      vector('PX4 姿态给定', '°', 'attitude_rpy_deg', {...attitude, ...output}),
      vector('PX4 实测姿态', '°', 'px4_attitude_rpy_deg', {...attitude, read: measuredAngle}),
      vector('欧拉角差（给定减实测）', '°', 'attitude_error', {...output, axes: rpy,
        read: (s, i) => angleError(number(s.attitude_rpy_deg?.[i]) - number(measuredAngle(s, i)))}),
      vector('给定四元数', '无量纲', 'attitude_quaternion_wxyz', {...output, axes: ['W', 'X', 'Y', 'Z']}),
      vector('视觉姿态（画面 NED）', '°', 'visual_attitude_rpy_deg', {...attitude, ...feedback}),
      scalar('视觉 Yaw 给定', '°', 'visual_yaw_target_deg', {angular: true}),
      scalar('视觉到 PX4 航向偏移', '°', 'visual_to_px4_yaw_offset_deg', {angular: true}),
    ]],
    ['角速度环', [
      vector('PX4 实测机体角速度', '°/s', 'px4_body_rates_deg_s', {axes: ['P', 'Q', 'R'],
        when: s => s.px4_attitude_valid !== false}),
    ], '当前链路可记录 PX4 实测角速度。飞控内部角速度给定和 PID 分项需要 PX4 ULog。'],
    ['推力与控制状态', [
      scalar('总推力指令', '归一化推力', 'thrust', output),
      scalar('悬停推力估计', '归一化推力', 'hover_thrust_estimate'),
      flag('控制已运行', 'active'), flag('视觉有效', 'valid'), flag('掉标保持', 'holding'),
      flag('输出限幅', 'saturated'), flag('悬停推力学习', 'hover_thrust_observing'),
      flag('PX4 姿态有效', 'px4_attitude_valid'), flag('PX4 心跳有效', 'px4_heartbeat_valid'),
      flag('PX4 Offboard', 'px4_offboard'), flag('PX4 已解锁', 'px4_armed'),
      scalar('视觉观测帧龄', 'ms', 'age_ms'), scalar('PX4 姿态遥测帧龄', 'ms', 'px4_attitude_age_ms'),
      scalar('PX4 心跳帧龄', 'ms', 'heartbeat_age_ms'),
    ]],
  ];
  const series = [];
  const selected = new Set();
  const charts = [];
  for (const [group, metrics, note] of catalog) {
    const fieldset = document.createElement('fieldset');
    const heading = document.createElement('legend');
    heading.textContent = group;
    fieldset.append(heading);
    if (note) {
      const paragraph = document.createElement('p');
      paragraph.className = 'hint';
      paragraph.textContent = note;
      fieldset.append(paragraph);
    }
    for (const metric of metrics) {
      const row = document.createElement('div');
      row.className = 'trace-metric';
      const name = document.createElement('span');
      name.textContent = metric.name + ' · ' + metric.unit;
      row.append(name);
      (metric.axes ?? ['']).forEach((axis, i) => {
        const index = series.length;
        const title = axis ? metric.name + ' ' + axis : metric.name;
        series.push({
          index, title, unit: metric.unit, angular: metric.angular,
          read(s) {
            if (metric.when && !metric.when(s)) return NaN;
            const value = metric.read ? metric.read(s, i) : (metric.axes ? s[metric.path]?.[i] : s[metric.path]);
            return number(value) * (metric.scale ?? 1);
          },
        });
        const label = document.createElement('label');
        const box = document.createElement('input');
        box.type = 'checkbox';
        box.setAttribute('aria-label', group + ' ' + title);
        box.checked = metric.defaultAxis === i;
        if (box.checked) selected.add(index);
        box.onchange = () => {
          if (box.checked) selected.add(index);
          else selected.delete(index);
          buildPlots();
        };
        label.append(box, axis || '绘制');
        row.append(label);
      });
      fieldset.append(row);
    }
    get('traceMetrics').append(fieldset);
  }

  const priorities = {coordinates: 0, control: 1, status: 2};
  const staleAfter = [0.45, 0.8, 2.5];
  function decode(record) {
    const priority = priorities[record?.source];
    const t = Date.parse(record?.time) / 1000;
    if (!Number.isInteger(priority) || !Number.isFinite(t)) return null;
    if (record.error) return {priority, t, error: true};
    let data = priority === 1 ? record.data : record.data?.landing;
    if (!data || typeof data !== 'object') return null;
    if (data.visual_attitude_rpy_deg === undefined && Array.isArray(data.tag_pad_mm) && Array.isArray(record.data?.tags)) {
      const tag = record.data.tags.find(item => data.tag_pad_mm.every(
        (value, i) => Number.isFinite(value) && value === item?.tag_in_pad?.xyz?.[i]
      ));
      const pose = tag?.pose?.aircraft_attitude;
      if (pose && !pose.approximate) {
        data = {...data, visual_attitude_rpy_deg: [pose.roll_deg, pose.pitch_deg, pose.yaw_deg]};
      }
    }
    const values = Float64Array.from(series, item => item.read(data));
    if (!values.some(Number.isFinite)) return null;
    const modeRecorded = Object.hasOwn(data, 'px4_offboard');
    const mode = data.px4_heartbeat_valid !== false && typeof data.px4_offboard === 'boolean' ? {
      offboard: data.px4_offboard,
      name: data.px4_flight_mode,
    } : null;
    return {priority, t, values, modeRecorded, mode, stream: record.data?.stream_id};
  }
  function history() {
    return {samples: [], latest: [], available: new Set(), modeRecorded: false,
      stream: undefined, lastPriority: undefined, lastTime: -Infinity};
  }
  function append(store, point) {
    const {t, priority} = point;
    if (t < store.lastTime) return;
    if (store.latest.slice(0, priority).some((time, i) => t - time < staleAfter[i])) return;
    store.latest[priority] = point.error ? -Infinity : t;
    if (point.error) {
      if (priority === store.lastPriority) {
        store.samples.push({t});
        store.lastPriority = undefined;
        store.lastTime = t;
      }
      return;
    }
    const restart = point.stream != null && store.stream != null && point.stream !== store.stream;
    if (restart || t - store.lastTime > staleAfter[store.lastPriority]) {
      if (store.lastPriority != null) store.samples.push({t: (t + store.lastTime) / 2});
    }
    if (point.stream != null) store.stream = point.stream;
    store.samples.push(point);
    store.modeRecorded ||= point.modeRecorded;
    store.lastTime = t;
    store.lastPriority = priority;
    point.values.forEach((value, index) => { if (Number.isFinite(value)) store.available.add(index); });
  }
  function lowerBound(samples, t) {
    let lo = 0, hi = samples.length;
    while (lo < hi) {
      const mid = (lo + hi) >>> 1;
      if (samples[mid].t < t) lo = mid + 1;
      else hi = mid;
    }
    return lo;
  }
  function offboardIntervals(samples, first, last, {start, end}) {
    const intervals = [];
    for (let i = Math.max(0, first - 1); i < last; i++) {
      const sample = samples[i];
      if (!sample.mode?.offboard) continue;
      const enter = Math.max(start, sample.t);
      const exit = Math.min(end, samples[i + 1]?.t ?? Infinity, sample.t + staleAfter[sample.priority]);
      if (exit <= enter) continue;
      const previous = intervals.at(-1);
      if (previous && previous[1] === enter) previous[1] = exit;
      else intervals.push([enter, exit]);
    }
    return intervals;
  }
  const live = history();
  const liveStart = Date.now() / 1000;
  let lastLiveTrim = liveStart;
  let log = null, logOrigin = 0, logEnd = 0, logCursor = 0;
  let importId = 0, logMessage = '选择已保存的系统日志（JSONL）';
  let pausedAt = null, pauseSnapshot = null, playStart = null, logWindow = '0', liveWindow = '30';
  let hoveredTime = null;
  const liveNow = () => Date.now() / 1000;
  systemLog.subscribe(record => {
    const point = decode(record);
    if (!point) return;
    append(live, point);
    if (point.t - lastLiveTrim >= 1) {
      live.samples.splice(0, lowerBound(live.samples, point.t - 120));
      lastLiveTrim = point.t;
    }
  });
  function timeRange() {
    const seconds = Number(span.value);
    if (source.value === 'live') {
      const end = pausedAt ?? liveNow();
      return {start: Math.max(liveStart, end - seconds), end: Math.max(liveStart + 1, end), cursor: end, origin: liveStart};
    }
    const start = seconds ? Math.max(0, logCursor - seconds) : 0;
    const end = seconds ? Math.min(logEnd, start + seconds) : logEnd;
    return {start: logOrigin + start, end: logOrigin + Math.max(end, start + .001), cursor: logOrigin + logCursor, origin: logOrigin};
  }
  function buildPlots() {
    charts.length = 0;
    plots.replaceChildren();
    get('traceCount').textContent = '（' + selected.size + ' 条）';
    const units = new Map();
    for (const item of series) {
      if (!selected.has(item.index)) continue;
      if (!units.has(item.unit)) units.set(item.unit, []);
      units.get(item.unit).push(item);
    }
    if (!units.size) units.set('', []);
    for (const [unit, items] of units) {
      const chart = document.createElement('section');
      chart.className = 'trace-chart';
      const heading = document.createElement('h3');
      heading.textContent = unit || '飞行模式时间轴';
      const legend = document.createElement('ul');
      legend.className = 'trace-legend';
      const traces = items.map((item, i) => {
        const entry = document.createElement('li');
        const dot = document.createElement('span');
        dot.className = 'trace-dot';
        const ink = color[i % color.length];
        dot.style.backgroundColor = ink;
        const value = document.createElement('strong');
        entry.append(dot, item.title, ' ', value);
        legend.append(entry);
        return {...item, ink, value, dash: Math.floor(i / color.length) % 3};
      });
      const canvas = document.createElement('canvas');
      canvas.setAttribute('aria-label', unit ? '跟踪曲线 · ' + unit : '飞行模式时间轴');
      canvas.textContent = '当前浏览器无法显示曲线。';
      canvas.onpointermove = event => {
        const {start, end} = timeRange();
        const fraction = (event.offsetX - 52) / (canvas.clientWidth - 68);
        hoveredTime = start + Math.max(0, Math.min(1, fraction)) * (end - start);
        render();
      };
      canvas.onpointerleave = () => { hoveredTime = null; render(); };
      chart.append(heading, legend, canvas);
      plots.append(chart);
      charts.push({canvas, unit, traces});
    }
    render();
  }

  const valueFormat = new Intl.NumberFormat('zh-CN', {maximumFractionDigits: 4});
  const formatted = value => Number.isFinite(value) ? valueFormat.format(value) : '—';
  function draw(chart, samples, first, last, range, cursor, intervals) {
    const {canvas, unit, traces} = chart;
    const width = canvas.clientWidth, height = canvas.clientHeight;
    if (width < 75 || height < 40) return;
    const ratio = window.devicePixelRatio || 1;
    const pixelWidth = Math.round(width * ratio), pixelHeight = Math.round(height * ratio);
    if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
      canvas.width = pixelWidth;
      canvas.height = pixelHeight;
    }
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const left = 52, right = width - 16, top = 12, bottom = height - 25;
    const x = time => left + (time - range.start) * (right - left) / (range.end - range.start);
    ctx.fillStyle = 'rgba(108, 226, 168, 0.15)';
    for (const [enter, exit] of intervals) ctx.fillRect(x(enter), top, x(exit) - x(enter), bottom - top);
    let min = Infinity, max = -Infinity;
    for (let i = first; i < last; i++) {
      for (const item of traces) {
        const value = samples[i].values?.[item.index];
        if (!Number.isFinite(value)) continue;
        min = Math.min(min, value);
        max = Math.max(max, value);
      }
    }
    const sample = samples[Math.min(last - 1, lowerBound(samples, cursor + 0.00001) - 1)];
    const fresh = sample?.values && cursor - sample.t <= staleAfter[sample.priority];
    for (const item of traces) {
      const label = formatted(fresh ? sample.values[item.index] : NaN);
      if (item.value.textContent !== label) item.value.textContent = label;
    }
    ctx.font = '11px Consolas, monospace';
    ctx.fillStyle = '#a6b7cd';
    const hasValues = Number.isFinite(min);
    if (!hasValues) { min = 0; max = 1; }
    else if (unit === '状态') { min = -.1; max = 1.1; }
    else {
      const padding = Math.max((max - min) * .1, Math.abs(max) * .015, .0001);
      min -= padding;
      max += padding;
    }
    const y = value => bottom - (value - min) * (bottom - top) / (max - min);
    const yTicks = !hasValues ? [] : unit === '状态' ? [0, 1] :
      [min, min + (max-min)/4, (min+max)/2, max - (max-min)/4, max];
    ctx.lineWidth = 1;
    ctx.textAlign = 'right';
    for (const value of yTicks) {
      const at = y(value);
      ctx.strokeStyle = '#26364a';
      ctx.beginPath(); ctx.moveTo(left, at); ctx.lineTo(right, at); ctx.stroke();
      ctx.fillText(Number(value.toPrecision(3)).toString(), left - 7, at + 4);
    }
    const xTicks = width < 460 ? 4 : 6;
    for (let i = 0; i <= xTicks; i++) {
      const time = range.start + i * (range.end - range.start) / xTicks;
      const at = x(time);
      ctx.strokeStyle = '#26364a';
      ctx.beginPath(); ctx.moveTo(at, top); ctx.lineTo(at, bottom); ctx.stroke();
      ctx.textAlign = i === 0 ? 'left' : i === xTicks ? 'right' : 'center';
      ctx.fillText((time - range.origin).toFixed(range.end - range.start < 12 ? 1 : 0) + ' s', at, bottom + 17);
    }
    if (!hasValues && traces.length) {
      ctx.textAlign = 'center';
      ctx.fillText('当前时间段没有所选数据', width / 2, height / 2);
    }
    ctx.save();
    ctx.beginPath(); ctx.rect(left, top - 1, right - left, bottom - top + 2); ctx.clip();
    for (const item of traces) {
      ctx.strokeStyle = item.ink;
      ctx.lineWidth = 1.6;
      ctx.setLineDash([[], [6, 3], [2, 3]][item.dash]);
      ctx.beginPath();
      let previous = NaN, connected = false, bucket = null;
      function flush() {
        if (!bucket) return;
        const points = [...new Set([bucket.first, bucket.min, bucket.max, bucket.last])].sort((a, b) => a.i - b.i);
        for (const point of points) {
          if (!connected) {
            ctx.moveTo(point.x, y(point.value));
            ctx.lineTo(point.x + .2, y(point.value));
          } else ctx.lineTo(point.x, y(point.value));
          connected = true;
        }
        bucket = null;
      }
      for (let i = first; i < last; i++) {
        const sample = samples[i], value = sample.values?.[item.index];
        if (!Number.isFinite(value) || (item.angular && Math.abs(value - previous) > 180)) {
          flush();
          connected = false;
        }
        previous = value;
        if (!Number.isFinite(value)) continue;
        const point = {i, x: x(sample.t), value};
        const column = Math.floor(point.x);
        if (bucket?.column !== column) {
          flush();
          bucket = {column, first: point, min: point, max: point, last: point};
        } else {
          if (value < bucket.min.value) bucket.min = point;
          if (value > bucket.max.value) bucket.max = point;
          bucket.last = point;
        }
      }
      flush();
      ctx.stroke();
    }
    if (hoveredTime != null || source.value === 'log') {
      const at = x(cursor);
      ctx.lineWidth = 1;
      ctx.strokeStyle = '#c8d4e5';
      ctx.setLineDash([3, 3]);
      ctx.beginPath(); ctx.moveTo(at, top); ctx.lineTo(at, bottom); ctx.stroke();
    }
    ctx.restore();
  }
  function render() {
    if (!panel.open || workspacePanel.hidden) return;
    const isLive = source.value === 'live';
    const data = isLive ? pauseSnapshot ?? live : log;
    const range = timeRange();
    const cursor = hoveredTime ?? range.cursor;
    const samples = data?.samples ?? [];
    const first = lowerBound(samples, range.start);
    const last = lowerBound(samples, range.end + .00001);
    const intervals = markOffboard.checked ? offboardIntervals(samples, first, last, range) : [];
    const modeSample = samples[lowerBound(samples, cursor + .00001) - 1];
    const mode = modeSample?.mode && cursor - modeSample.t <= staleAfter[modeSample.priority] ? modeSample.mode : null;
    const modeText = mode ? 'PX4 模式 · ' + (mode.name ?? (mode.offboard ? 'OFFBOARD' : '其他模式')) :
      !isLive && log && !log.modeRecorded ? '此日志未记录 PX4 飞行模式' : 'PX4 飞行模式未知 · 等待有效心跳';
    if (flightMode.textContent !== modeText) flightMode.textContent = modeText;
    for (const chart of charts) draw(chart, samples, first, last, range, cursor, intervals);
    const missing = [...selected].filter(i => !data?.available.has(i)).map(i => series[i].title);
    get('traceAvailability').textContent = !selected.size ? '请勾选要绘制的量。' : samples.length && missing.length ?
      '数据源暂无：' + missing.join('、') : '';
    const message = isLive ? (pausedAt != null ? '实时画面已暂停' :
      liveNow() - live.lastTime > 2.5 ? '等待实时控制数据' : '实时 · 时间从打开页面算起') : logMessage;
    const displayed = hoveredTime == null ? message : message + ' · 光标 ' + (cursor - range.origin).toFixed(2) + ' s';
    if (status.textContent !== displayed) status.textContent = displayed;
  }
  function buttons() {
    const isLive = source.value === 'live';
    get('traceTimeline').hidden = isLive;
    get('traceFileField').hidden = isLive;
    span.options[span.options.length - 1].hidden = isLive;
    playback.disabled = !isLive && !log;
    playback.textContent = isLive ? (pausedAt == null ? '暂停实时' : '继续实时') : (playStart == null ? '播放日志' : '暂停回放');
    seek.disabled = !log;
    seek.max = logEnd;
    seek.value = logCursor;
    get('traceTime').textContent = logCursor.toFixed(2) + ' / ' + logEnd.toFixed(2) + ' s';
  }
  source.onchange = () => {
    playStart = null;
    span.value = source.value === 'live' ? liveWindow : logWindow;
    hoveredTime = null;
    buttons();
    render();
  };
  span.onchange = () => {
    if (source.value === 'live') liveWindow = span.value;
    else logWindow = span.value;
    hoveredTime = null;
    render();
  };
  markOffboard.onchange = render;
  playback.onclick = () => {
    if (source.value === 'live') {
      pausedAt = pausedAt == null ? liveNow() : null;
      pauseSnapshot = pausedAt == null ? null : {...live, samples: live.samples.slice(), available: new Set(live.available)};
    } else if (log) {
      if (playStart != null) playStart = null;
      else {
        if (logCursor >= logEnd) logCursor = 0;
        playStart = performance.now() / 1000 - logCursor;
      }
    }
    hoveredTime = null;
    buttons();
    render();
  };
  seek.oninput = () => {
    playStart = null;
    logCursor = Number(seek.value);
    hoveredTime = null;
    buttons();
    render();
  };

  get('traceFile').onchange = async event => {
    const file = event.target.files[0];
    if (!file) return;
    event.target.value = '';
    const request = ++importId;
    log = null; logOrigin = 0; logEnd = 0; logCursor = 0; playStart = null; hoveredTime = null;
    logMessage = '正在读取 ' + file.name;
    buttons();
    render();
    const points = [];
    let start, end, buffer = '', skipped = 0;
    function accept(line) {
      if (!line.trim()) return;
      let row;
      try { row = JSON.parse(line); } catch { skipped++; return; }
      if (row?.source === 'recording') {
        const time = Date.parse(row.time) / 1000;
        if (Number.isFinite(time)) {
          if (row.event === 'start') start ??= time;
          if (row.event === 'stop') end = time;
        }
      }
      const point = decode(row);
      if (point) points.push(point);
    }
    try {
      const reader = file.stream().pipeThrough(new TextDecoderStream()).getReader();
      try {
        while (true) {
          const {done, value} = await reader.read();
          if (request !== importId) return;
          if (done) break;
          const lines = (buffer + value).split('\n');
          buffer = lines.pop();
          for (const line of lines) accept(line);
        }
      } finally { await reader.cancel(); reader.releaseLock(); }
      accept(buffer);
      points.sort((a, b) => a.t - b.t || a.priority - b.priority);
      const imported = history();
      for (const point of points) if (start == null || point.t >= start) append(imported, point);
      if (!imported.available.size) throw Error('找不到带时间戳的控制样本');
      logOrigin = start ?? imported.samples[0].t;
      logEnd = Math.max(.001, (end ?? imported.lastTime) - logOrigin, imported.lastTime - logOrigin);
      log = imported;
      logMessage = file.name + ' · ' + imported.samples.filter(point => point.values).length.toLocaleString() + ' 个样本' +
        (skipped ? ' · 已跳过 ' + skipped + ' 行无效 JSON' : '');
    } catch (error) {
      if (request !== importId) return;
      logMessage = '日志读取失败，' + error.message;
    }
    buttons();
    render();
  };
  panel.ontoggle = () => {
    if (!panel.open && playStart != null) { playStart = null; buttons(); }
    render();
  };
  new ResizeObserver(render).observe(plots);
  setInterval(() => {
    if (!panel.open || workspacePanel.hidden) return;
    if (source.value === 'live') {
      if (pausedAt == null) render();
    } else if (playStart != null) {
      logCursor = Math.min(logEnd, performance.now() / 1000 - playStart);
      if (logCursor >= logEnd) playStart = null;
      buttons();
      render();
    }
  }, 100);
  buildPlots();
  buttons();
})();

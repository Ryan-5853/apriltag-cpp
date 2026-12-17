'use strict';

(() => {
  const get = (id) => document.getElementById(`yaw-${id}`);
  let status = {};
  let lease;
  let operation = false;
  let displayedSettings;
  let initialized = false;
  let error = '';
  let displayedModel;
  let refreshRevision = 0;

  function render() {
    get('state').textContent = status.collecting ? '正在采样' : status.follow ? '动捕实时追踪已启用' :
      status.open_loop_tracking ? '飞机开环追踪已启用' :
      status.tracking ? '三维追踪已启用' :
      status.extension ? '等待补采新增切片' : status.model ? '三维模型可用' : status.model_stale ? '原点已更新，请重新标定 yaw' :
      status.planar_ready ? '等待 yaw 标定' : '等待平面模型';
    get('sampling-fields').disabled = operation || !status.ready;
    const plan = status.extension;
    get('extra').hidden = get('plan').hidden = !plan;
    get('regular').hidden = Boolean(plan);
    if (plan) {
      get('plan').textContent = `底座 ${plan.old_tick} → ${plan.new_tick} ticks。保留 ${plan.start} 个旧点，新增指令 ${plan.goals.join('、')} ticks。请连接设备，核对动捕原点和末端姿态。完成后到页面顶部生成反向表。`;
      get('retry').hidden = status.visited <= plan.start;
    }
    get('restart').hidden = !status.visited;
    get('query').disabled = operation || !status.model || !status.planar_ready;
    get('start').disabled = operation || !status.ready || !status.model;
    get('follow').disabled = operation || !status.ready || !status.model;
    get('acceleration').disabled = operation || status.tracking;
    get('send').disabled = operation || !lease;
    get('stop').disabled = operation || !(status.collecting || status.tracking);
    get('stop').textContent = status.open_loop_tracking ? '停止发送' : '停止并保持';
    get('progress').textContent = [status.progress, status.total ? `${status.visited}/${status.total} 个实测点` : '',
      status.end_ticks ? `采样 ID 5 / 6 (${status.end_ticks.join(', ')}) ticks` : '']
      .filter(Boolean).join(' · ');
    get('error').textContent = error || status.error || '';
    get('error').hidden = !get('error').textContent;
    const live = status.follow;
    get('follow-status').textContent = live ? [live.state,
      live.target_xyz_mm ? `目标 XYZ ${live.target_xyz_mm.map((q) => q.toFixed(1)).join(', ')} mm` : '',
      live.command_ticks ? `已下发 ${live.command_ticks.join(', ')} ticks` : '',
      live.lookup_ms !== null ? `查表 ${live.lookup_ms.toFixed(2)} ms` : ''].filter(Boolean).join(' · ') :
      '追踪目标刚体沿动捕 Y+ 偏移 200 mm 的目标点';
    const slices = status.model?.slices;
    const revision = JSON.stringify(slices);
    if (revision !== displayedModel) {
      displayedModel = revision;
      get('slices').hidden = !slices;
      get('slice-rows').replaceChildren(...(slices || []).map((slice) => {
        const tr = document.createElement('tr');
        const cells = [slice.command_ticks, slice.feedback_ticks, `${slice.angle_deg.toFixed(2)}°`,
          `${slice.rms_mm.toFixed(2)} mm`, slice.samples];
        cells.forEach((value) => {
          tr.insertCell().textContent = value;
        });
        return tr;
      }));
    }
  }

  async function refresh() {
    const revision = ++refreshRevision;
    const next = await request('yaw');
    if (revision !== refreshRevision) return;
    status = next;
    if (lease && (!status.tracking || lease.session !== status.session)) lease = undefined;
    const settings = status.settings;
    const encoded = JSON.stringify(settings);
    if (encoded !== displayedSettings) {
      displayedSettings = encoded;
      if (settings) {
        get('low').value = settings.range[0];
        get('high').value = settings.range[1];
        get('count').value = settings.count;
        get('points').value = settings.points_per_slice;
      }
    }
    if (!initialized) {
      initialized = true;
      get('speed').value = status.default_speed;
      if (status.end_ticks) get('manual-end').checked = true;
    }
  }

  async function perform(action) {
    if (operation) return;
    operation = true;
    error = '';
    render();
    try {
      await action();
      await refresh();
    } catch (exc) {
      error = exc.message;
    } finally {
      operation = false;
      render();
    }
  }

  for (const id of ['append', 'retry']) {
    get(id).onclick = () => {
      const retry = id === 'retry';
      if (window.confirm((retry ? '将丢弃本次新增部分的采样进度。' : '') +
        '机械臂将移动至新增切片及原有平面采样点。请确认全程无干涉、动捕有效、相机与底座相对位置未变。'))
        perform(() => request('yaw/collect', {session: status.session, append: true, retry}));
    };
  }
  get('sampling').addEventListener('submit', (event) => {
    event.preventDefault();
    if (status.extension) return;
    if (status.complete && !window.confirm('这会从头采集并替换此实例的全部 Yaw 样本，确认继续？')) return;
    const restart = event.submitter === get('restart');
    perform(() => request('yaw/collect', { session: status.session, restart,
      manual_end: get('manual-end').checked,
      range: [get('low').valueAsNumber, get('high').valueAsNumber],
      count: get('count').valueAsNumber, points_per_slice: get('points').valueAsNumber }));
  });
  get('start').addEventListener('click', () => perform(async () => {
    const session = status.session;
    const { token } = await request('yaw/start', { session });
    lease = { session, token };
  }));
  get('follow').addEventListener('click', () => {
    const acceleration = get('acceleration');
    if (acceleration.reportValidity()) {
      perform(() => request('yaw/follow', { session: status.session, acceleration: acceleration.valueAsNumber }));
    }
  });
  get('tracking').addEventListener('submit', (event) => {
    event.preventDefault();
    perform(async () => {
      const xyz = ['x', 'y', 'z'].map((axis) => get(axis).valueAsNumber);
      const send = event.submitter === get('send');
      const result = await (send ? request('yaw/target', { ...lease, xyz, speed: get('speed').valueAsNumber }) :
        request('yaw/query', { xyz }));
      get('result').textContent = `${send ? '已下发' : '预测'} ID 1–4 · ${result.command_ticks.join(', ')} ticks · ` +
        `yaw ${result.yaw_deg.toFixed(2)}°`;
    });
  });
  get('stop').addEventListener('click', () => perform(async () => {
    await request('yaw/stop', lease || { session: status.session });
    lease = undefined;
  }));

  async function poll() {
    if (!operation) {
      try {
        await refresh();
      } catch (exc) {
        get('state').textContent = exc.message;
        setTimeout(poll, 800);
        return;
      }
      render();
    }
    setTimeout(poll, status.follow ? 250 : 800);
  }

  poll();
})();

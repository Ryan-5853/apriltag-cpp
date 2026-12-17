'use strict';

const byId = (id) => document.getElementById(id);
const port = byId('port');
const baud = byId('baud');
const connect = byId('connect');
const refresh = byId('refresh');
const notice = byId('notice');
const cards = new Map();
let state;
let workflowEpoch;
let pollingError = '';
let busy = false;
let revision = 0;

async function request(path, body) {
  const headers = {};
  if (path !== 'state' && workflowEpoch) headers['X-Workflow-Epoch'] = workflowEpoch;
  const options = { headers };
  if (body !== undefined) {
    headers['Content-Type'] = 'application/json';
    options.method = 'POST';
    options.body = JSON.stringify(body);
  }
  let response;
  try {
    response = await fetch(`api/${path}`, options);
  } catch {
    throw new Error('本地服务暂时无法访问，请确认启动窗口仍在运行。');
  }
  let data;
  try {
    data = await response.json();
  } catch {
    throw new Error(`本地接口返回了非 JSON 响应（HTTP ${response.status}），请检查打开的服务地址。`);
  }
  if (!response.ok) throw new Error(data.error || '请求失败');
  return data;
}

function showNotice(message) {
  notice.hidden = !message;
  notice.textContent = message || '';
}

async function loadPorts() {
  try {
    const { ports, baud_rates: rates } = await request('ports');
    const selectedPort = state?.port || port.value;
    const selectedBaud = state?.port ? String(state.baud) : baud.value;
    port.replaceChildren(...ports.map(({ device, description }) =>
      new Option(`${device} · ${description || '串口'}`, device)));
    if (!ports.length) port.append(new Option('未发现串口设备', ''));
    if (ports.some(({ device }) => device === selectedPort)) port.value = selectedPort;
    baud.replaceChildren(...rates.map((rate) => new Option(rate, rate)));
    baud.value = selectedBaud;
    render();
  } catch (error) {
    showNotice(error.message);
  }
}

function makeCard(joint) {
  const card = byId('joint-template').content.firstElementChild.cloneNode(true);
  const find = (selector) => card.querySelector(selector);
  const slider = find('input[type="range"]');
  const simulationInput = find('[data-sim]');
  const controls = {};
  for (const button of card.querySelectorAll('button')) {
    const { action, end } = button.dataset;
    controls[end || action] = button;
    button.addEventListener('click', () => {
      const payload = { id: joint.id };
      if (action === 'extend') {
        const side = state.draft.left !== null ? 'left' : 'right';
        const tick = state.draft[side];
        const count = find('.base-extension input').valueAsNumber;
        if (window.confirm(`请确认相机和底座相对位置未变化。将底座${side === 'left' ? '左' : '右'}端扩至 ${tick} ticks，计划新增 ${count} 片。将断开串口并切换到新实例，原实例保留。确认继续？`))
          operate('workflows/extend', {side, tick, count});
        return;
      }
      if (end) payload.end = end;
      if (action === 'simulate-position') payload.ticks = simulationInput.valueAsNumber;
      operate(action, payload);
    });
  }
  find('h3').textContent = joint.label;
  find('.joint-id').textContent = `ID ${joint.id} · ${joint.name}`;
  find('progress').setAttribute('aria-label', `${joint.label}归一化回读`);
  slider.setAttribute('aria-label', `${joint.label}归一化运动目标`);
  const view = { card, find, slider, simulationInput, controls, target: null, savedAt: null };
  slider.addEventListener('input', () => {
    view.target = Number(slider.value);
    find('.target-value').textContent = view.target.toFixed(2);
  });
  slider.addEventListener('change', async () => {
    const accepted = await operate('move', { id: joint.id, normalized: Number(slider.value) });
    if (!accepted) view.target = null;
    render();
  });
  byId('joints').append(card);
  cards.set(joint.id, view);
  return view;
}

function renderJoint(joint) {
  const view = cards.get(joint.id) || makeCard(joint);
  const { card, find, slider, simulationInput, controls } = view;
  const draft = state.draft?.id === joint.id ? state.draft : null;
  const live = joint.ticks !== null;
  const calibration = joint.calibration;
  const savedAt = calibration?.calibrated_at;
  if (view.savedAt !== savedAt || !state.session || draft) view.target = null;
  view.savedAt = savedAt;
  card.dataset.calibrating = Boolean(draft);
  const status = find('.joint-status');
  status.dataset.online = live;
  status.textContent = live ? '回读正常' : (state.session ? '无有效回读' : '未连接');
  find('.degrees').textContent = live ? `${joint.degrees.toFixed(2)}°` : '—';
  find('.ticks').textContent = live ? `${joint.ticks} ticks` : '— ticks';
  const band = joint.deadband ? ` · 死区 CW/CCW ${joint.deadband.cw}/${joint.deadband.ccw}` : '';
  find('.joint-load').textContent = live && joint.load != null ? `负载 ${(joint.load / 10).toFixed(1)}%${band}` : '';
  const range = find('.cal-range');
  range.textContent = calibration ? `已保存 · 左 ${calibration.left.ticks} / 右 ${calibration.right.ticks} ticks` : '待标定';
  if (calibration && joint.servo && !joint.compatible) range.textContent = '当前舵机参数与已存标定不匹配';
  find('.feedback').hidden = joint.normalized === null;
  find('progress').value = joint.normalized ?? 0;
  find('.feedback span').textContent = `回读 ${joint.normalized?.toFixed(3) ?? '—'}`;
  const canMove = live && joint.compatible && joint.in_range && !state.draft && !state.spatial_busy;
  slider.disabled = busy || !canMove;
  const target = view.target ?? joint.normalized;
  slider.value = target ?? 0;
  find('.target-value').textContent = target === null ? '—' : target.toFixed(2);
  controls.hold.disabled = busy || !canMove;
  controls.grasp.hidden = joint.name !== 'gripper';
  controls.grasp.disabled = busy || !canMove;
  controls.begin.disabled = busy || state.spatial_busy || !live || Boolean(state.draft && !draft);
  controls.begin.textContent = draft ? '重置标定' : (calibration ? '重新标定' : '开始标定');
  find('.calibration').hidden = !draft;
  find('.simulator').hidden = !state.simulator;
  simulationInput.disabled = busy || !draft;
  controls['simulate-position'].disabled = simulationInput.disabled;
  const expandable = Boolean(draft && joint.id === 1 && joint.compatible);
  find('.base-extension').hidden = controls.extend.hidden = !expandable;
  if (draft) {
    controls.extend.disabled = busy || !live || draft.wrapped || (draft.left === null) === (draft.right === null);
    for (const end of ['left', 'right']) {
      const label = end === 'left' ? '左端' : '右端';
      controls[end].textContent = draft[end] === null ? `采集${label}` : `${label} ${draft[end]} · 重采`;
      controls[end].disabled = busy || !live || draft.wrapped;
    }
    controls.save.disabled = busy || !live || draft.wrapped || draft.left === null ||
      draft.right === null || draft.left === draft.right;
    controls.cancel.disabled = busy;
  }
  const error = joint.error || (draft?.wrapped ? '检测到跨编码器零点，请重置并采集连续区间。' :
    (joint.in_range === false && !draft ? '当前位置越界，请释放该轴并手动移回标定范围。' : ''));
  find('.joint-error').textContent = error;
  find('.joint-error').hidden = !error;
}

function render() {
  const connected = Boolean(state?.session);
  const marker = byId('connection');
  marker.dataset.connected = connected;
  marker.textContent = connected ? `${state.port} · ${state.baud} baud` : '未连接';
  port.disabled = baud.disabled = refresh.disabled = busy || connected;
  connect.textContent = connected ? '断开连接' : '连接设备';
  connect.disabled = busy || state?.spatial_busy || (!connected && !port.value);
  if (!state) return;
  byId('file').textContent = state.calibration_file;
  byId('online').textContent = `${state.joints.filter((joint) => joint.ticks !== null).length} / 6 可读`;
  byId('calibrated').textContent = `${state.joints.filter((joint) => joint.calibration).length} / 6 已保存`;
  for (const joint of state.joints) renderJoint(joint);
}

async function updateState() {
  const attempted = revision;
  const next = await request('state');
  if (attempted !== revision) return;
  const epoch = next?.workflow?.epoch;
  if (typeof epoch !== 'string') {
    throw new Error('当前地址返回了旧版或不匹配的标定接口。请退出旧服务后重新启动，或换一个端口。');
  }
  if (workflowEpoch && workflowEpoch !== epoch) {
    window.location.reload();
    return;
  }
  workflowEpoch = epoch;
  if (state?.session !== next.session) {
    for (const view of cards.values()) view.target = null;
  }
  if (pollingError && notice.textContent === pollingError) showNotice('');
  pollingError = '';
  if (next.error && state?.error !== next.error) showNotice(next.error);
  state = next;
  render();
  window.dispatchEvent(new CustomEvent('arm-state-updated', { detail: next }));
}

async function operate(action, payload = {}) {
  if (busy) return false;
  if (action === 'begin' && !state?.simulator &&
      !window.confirm('请先托住机械臂。继续后将关闭该轴扭矩，关节可能因重力下落。')) return false;
  busy = true;
  revision += 1;
  showNotice('');
  render();
  let accepted = false;
  try {
    await request(action, { ...payload, session: state?.session });
    if (action === 'hold') cards.get(payload.id).target = null;
    if (action === 'grasp') {
      cards.get(payload.id).target = 0;
      showNotice('已发送夹爪收紧指令（归一化 0）');
    }
    accepted = true;
  } catch (error) {
    showNotice(error.message);
  } finally {
    try {
      await updateState();
    } catch (error) {
      showNotice(error.message);
    }
    busy = false;
    render();
  }
  return accepted;
}

async function poll() {
  try {
    if (!busy) await updateState();
  } catch (error) {
    state = undefined;
    for (const { card } of cards.values()) card.remove();
    cards.clear();
    render();
    window.dispatchEvent(new CustomEvent('arm-state-updated', { detail: null }));
    pollingError = error.message;
    showNotice(pollingError);
  } finally {
    setTimeout(poll, 200);
  }
}

port.addEventListener('change', render);
refresh.addEventListener('click', loadPorts);
connect.addEventListener('click', () => state?.session ? operate('disconnect') :
  operate('connect', { port: port.value, baud: Number(baud.value) }));
loadPorts();
poll();

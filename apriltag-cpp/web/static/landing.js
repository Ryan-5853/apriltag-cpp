// Settings are read from the engine; no separate browser-side defaults.
const landingGroups = [
  ['控制参考系 / 相机外参', {
    camera_rpy_deg:'相机光学系→停机坪外参（非机体测量姿态）RzRyRx / 度 [roll,pitch,yaw]',
    camera_origin_pad_mm:'相机光心在停机坪的位置 / mm [X,Y,Z]',
    extrinsics_confirmed:'已确认固定相机外参、控制轴方向及 +Z 朝上',
    target_tag_id:'飞机底部 Tag ID', cg_offset_pad_mm:'Tag→重心偏移（停机坪轴，忽略机体姿态）/ mm [X,Y,Z]',
    target_pad_mm:'目标参考点 / mm [X,Y,Z]（相机中心预置 Z=300）'
  }],
  ['位置 PID → 速度（误差换算为 m）', {
    kp:'Kp / 1/s [X,Y,Z]',ki:'Ki / 1/s² [X,Y,Z]',kd:'Kd / 无量纲 [X,Y,Z]',
    integral_limit_m_s:'积分项限幅 / m/s [X,Y,Z]',deadband_mm:'位置死区 / mm [X,Y,Z]',
    max_speed_xy_m_s:'水平速度上限 / m/s', max_speed_z_m_s:'竖直速度上限 / m/s',
    max_accel_m_s2:'内部速度目标变化率上限 / m/s²', filter_tau_s:'视觉差分速度低通时间常数 / s', control_hz:'姿态发送频率 / Hz'
  }],
  ['板端速度 PID → 加速度', {
    velocity_kp:'速度 Kp / 1/s [X,Y,Z]',velocity_ki:'速度 Ki / 1/s² [X,Y,Z]',velocity_kd:'速度 Kd / 无量纲 [X,Y,Z]',
    velocity_integral_limit_m_s2:'速度积分项限幅 / m/s² [X,Y,Z]',velocity_derivative_tau_s:'速度环导数低通时间常数 / s',
    accel_xy_limit_m_s2:'水平加速度上限 / m/s²',accel_z_limit_m_s2:'竖直加速度上限 / m/s²',jerk_limit_m_s3:'加速度变化率上限 / m/s³'
  }],
  ['加速度 → 姿态四元数与归一化总推力', {
    max_tilt_deg:'最大合倾角 / 度',yaw_target_deg:'固定航向给定 / 度（visual_fixed 为画面北；visual_hold 忽略）',
    hover_thrust:'悬停推力初值 / 0～1（飞行中按视觉高度修正）',thrust_min:'最小归一化推力',thrust_max:'最大归一化推力',thrust_slew_per_s:'归一化推力变化率上限 / s',
    thrust_model_confirmed:'已核对推力初值、上下限和变化率'
  }],
  ['自动捕获', {
    capture_stable_s:'连续稳定时间 / s',
    capture_edge_margin_percent:'距画面每条边的最小留白 / %（全部四角）',
    capture_max_speed_xy_m_s:'捕获时的水平速度上限 / m/s',
    capture_max_speed_z_m_s:'捕获时的垂直速度上限 / m/s',
    capture_max_velocity_change_m_s:'相对稳定窗口起点的三维速度变化上限 / m/s',
    warmup_s:'自动切入 Offboard 前的设定值预流时间 / s',
  }],
  ['捕获后自动位姿调整', {
    post_capture_enabled:'启用捕获后流程（需要视觉航向模式）',
    post_capture_stable_s:'捕获后位置连续稳定时间 / s',
    post_capture_height_mm:'下降目标高度 / mm（停机坪坐标）',
    post_capture_descent_mm_s:'高度给定下降速率上限 / mm/s',
    post_capture_yaw_enabled:'捕获后自动转向（关闭时保持捕获航向）',
    post_capture_yaw_target_deg:'目标航向 / °（0° 画面上方，+90° 左方，−90° 右方）',
    post_capture_yaw_deg_s:'航向给定转动速率 / °/s'
  }],
  ['质量、时效与允许空间', {
    max_age_ms:'图像最大帧龄 / ms',
    min_margin:'最小决策裕量', max_reprojection_px:'最大重投影误差 / px',max_hamming:'允许纠错位数',
    max_position_jump_mm:'相邻控制采样位置跳变上限 / mm',workspace_radius_mm:'重心水平允许半径 / mm',
    min_height_mm:'重心最小允许高度 / mm', max_height_mm:'重心最大允许高度 / mm'
  }],
  ['视觉航向 / PX4 局部参考对齐', {
    yaw_reference:'航向控制参考',
    attitude_timeout_s:'PX4 ATTITUDE 遥测最大接收帧龄 / s（视觉航向必需）',
    yaw_alignment_tau_s:'视觉→PX4 航向偏移滤波时间常数 / s',
    yaw_alignment_max_jump_deg:'航向参考偏移跳变停发阈值 / 度',
    pad_x_heading_deg:'控制 +X 的航向 / 度（视觉模式相对画面北，px4_fixed 相对PX4北）',
    ned_alignment_confirmed:'已实测静态 PX4 NED 对齐（仅 px4_fixed 模式需要）',
    attitude_control_confirmed:'已确认 PX4 姿态估计有效、偏航给定正确，并配置 Offboard 丢失动作'
  }],
  ['板载串口 / 双向无线 / MAVLink 2', {
    serial_enabled:'打开串口（仅心跳；姿态输出另行启用）',serial_device:'串口设备绝对路径',serial_baud:'波特率（8N1）',
    serial_rtscts:'启用 RTS/CTS 硬件流控',source_system:'发送端 System ID',source_component:'发送端 Component ID',
    target_system:'PX4 System ID',target_component:'PX4 Component ID',heartbeat_timeout_s:'目标 PX4 心跳超时 / s'
  }]
];
function fillLanding(config) {
  if (!config) return;
  const root = document.getElementById('landingSettings');
  const openGroups = new Set([...root.querySelectorAll('details[open]')].map(group => group.dataset.group));
  root.replaceChildren();
  for (const [title, fields] of landingGroups) {
    const group = document.createElement('details');
    group.dataset.group = title;
    group.className = 'config-group';
    group.open = openGroups.has(title);
    const summary = document.createElement('summary');
    summary.textContent = title;
    const grid = document.createElement('div');
    grid.className = 'fields';
    group.append(summary, grid);
    for(const [key,label] of Object.entries(fields)) {
      if (!(key in config)) continue;
      const value=config[key],wrapper=document.createElement('label'),input=document.createElement(key==='yaw_reference'?'select':'input');
      input.dataset.landingKey=key;input.dataset.kind=Array.isArray(value)?'vector':typeof value;
      if(key==='yaw_reference'){
        for(const [id,text] of [['visual_hold','视觉：保持首次捕获时航向（无磁力计）'],['visual_fixed','视觉：固定画面航向给定'],['px4_fixed','PX4：固定局部航向给定']]){const option=document.createElement('option');option.value=id;option.textContent=text;input.append(option);}input.value=value;wrapper.append(document.createTextNode(label),input);
      }
      else if(typeof value==='boolean') { input.type='checkbox';input.checked=value;wrapper.className='check';wrapper.append(input,document.createTextNode(label)); }
      else {input.type=typeof value==='number'?'number':'text';input.step='any';input.required=true;input.value=Array.isArray(value)?value.join(', '):value;wrapper.append(document.createTextNode(label),input);}
      if(key==='post_capture_yaw_target_deg'){input.min='-180';input.max='180';}
      grid.append(wrapper);
    }
    if (grid.childElementCount) root.append(group);
  }
}
function readLanding() {
  const out={};
  for(const input of document.querySelectorAll('#controlSettings [data-landing-key]')) {
    const kind=input.dataset.kind;
    const value=kind==='boolean'?input.checked:kind==='vector'?readVector(input, 3, input.dataset.landingKey):kind==='number'?Number(input.value):input.value;
    if(kind==='number'&&!Number.isFinite(value))throw Error('参数必须是有限数值：'+input.dataset.landingKey);
    out[input.dataset.landingKey]=value;
  }
  return out;
}
const controlStart = document.getElementById('controlStart');
const controlStop = document.getElementById('controlStop');
let controlState = null, controlPending = false, controlRevision = 0, controlCameraOnline = false;

function updateControlButtons() {
  controlStart.disabled = controlPending || !controlCameraOnline || !controlState || controlState.disabled === true || controlState.enabled;
  // If state is unknown, still allow a stop request.
  controlStop.disabled = controlPending || controlState?.enabled === false;
}

document.addEventListener('camerastatechange', event => {
  controlCameraOnline = event.detail === true;
  updateControlButtons();
});

function renderLanding(s) {
  controlState = s;
  const mode = s.holding ? ['闭环保持', 'warning'] : s.active ? ['闭环输出中', 'ok'] :
    s.enabled ? ['闭环等待目标', 'pending'] : ['闭环关闭', ''];
  workspace.show('controlBadge', ...mode);
  const xyz=(v,d=2)=>Array.isArray(v)?v.map(n=>Number(n).toFixed(d)).join(', '):'—';
  const capture={waiting:'等待自动捕获条件',flight_untracked:'等待首次 PX4 上锁心跳',beep_sent:'已发送鸣叫指令，等待切入',
    requested:'已请求 Offboard，等待 PX4 确认',unconfirmed:'PX4 未确认切入 Offboard，本次飞行不再请求',
    offboard:'PX4 已进入 Offboard',offboard_exited:'已退出 Offboard，本次飞行不再自动切入'}[s.capture_state];
  const postCapture={unavailable:'捕获后流程需要视觉航向和允许范围内的目标高度',
    stabilizing:`捕获后等待稳定（已连续 ${s.post_capture_stable_s?.toFixed(1)??'0.0'} s）`,
    adjusting:s.post_capture_yaw_enabled?'捕获后正在调整高度和航向':'捕获后正在调整高度',holding:'位姿调整完成，保持给定',cancelled:'捕获后流程已结束'}[s.post_capture_state];
  workspace.show('landingState', [s.message,capture,postCapture,s.post_capture_paused?'等待画面内有效目标':''].filter(Boolean).join(' · ') || mode[0], mode[1]);
  document.getElementById('landingPosition').textContent=`Tag [${xyz(s.tag_pad_mm)}] mm · 重心 [${xyz(s.cg_pad_mm)}] mm · 目标 [${xyz(s.target_pad_mm)}] mm`;
  const output=s.holding?'保持上一组设定值':s.active?'发送中':s.enabled?'等待首个有效目标':'未发送';
  document.getElementById('landingOutput').textContent=`控制给定姿态（PX4 NED / FRD）R/P/Y [${xyz(s.attitude_rpy_deg)}]° · 归一化总推力 ${s.thrust?.toFixed(4)??'—'} · 悬停推力估计 ${s.hover_thrust_estimate?.toFixed(4)??'—'}（${s.hover_thrust_observing?'采样中':'暂停学习'}） · 给定四元数 wxyz [${xyz(s.attitude_quaternion_wxyz,4)}] · ${output}${s.saturated?' · 输出受限':''}`;
  document.getElementById('landingDynamics').textContent=`板端误差 [${xyz(s.error_mm)}] mm · 视觉速度 [${xyz(s.valid?s.velocity_measured_pad_m_s:null,3)}] m/s · 内部速度目标 [${xyz(s.velocity_target_pad_m_s,3)}] m/s · 内部加速度 [${xyz(s.acceleration_target_pad_m_s2,3)}] m/s²`;
  document.getElementById('landingLink').textContent=`串口 ${s.serial_open?'已打开':'关闭'} ${s.serial_device??''} @ ${s.serial_baud??'—'} · PX4 心跳 ${s.px4_heartbeat_valid?'有效':'无效'} · 帧龄 ${s.age_ms?.toFixed(1)??'—'} ms · 质量 ${s.observation_reason??'—'} · 连续帧 ${s.stable_frames??0} · 发送帧 ${s.tx_frames??0} · ${s.serial_error??''}`;
  document.getElementById('landingYaw').textContent=`航向模式 ${s.yaw_reference??'px4_fixed'} · PX4 姿态遥测 ${s.px4_attitude_valid?'有效':'无效'} · 局部 Yaw ${s.px4_yaw_deg?.toFixed(2)??'—'}° · 视觉 Yaw 给定 ${s.visual_yaw_target_deg?.toFixed(2)??'—'}° · 视觉→PX4 偏移 ${s.visual_to_px4_yaw_offset_deg?.toFixed(2)??'—'}°`;
  updateControlButtons();
}
async function pollLanding() {
  const revision = controlRevision;
  try {
    if (controlPending) return;
    const response = await fetch('/api/control', {cache:'no-store', signal:AbortSignal.timeout(2000)});
    if (!response.ok) throw Error('控制状态不可用');
    const data = await response.json();
    if (data.error) throw Error(data.error);
    if (revision !== controlRevision) return;
    systemLog.update('control', data);
    renderLanding(data);
  } catch (error) {
    if (revision !== controlRevision) return;
    systemLog.error('control', error.message);
    controlState = null;
    workspace.show('controlBadge', '闭环状态未知', 'error');
    workspace.show('landingState', '闭环状态连接中断，正在重连。', 'error');
    for (const id of ['landingPosition', 'landingOutput', 'landingDynamics', 'landingLink', 'landingYaw']) workspace.show(id, '—');
    updateControlButtons();
  } finally {
    setTimeout(pollLanding, 200);
  }
}
for (const [action, button] of [['start', controlStart], ['stop', controlStop]]) {
  const starting = action === 'start';
  button.onclick = async () => {
    controlPending = true;
    controlRevision++;
    updateControlButtons();
    workspace.busy(button, true);
    workspace.show('controlFeedback', starting ? '正在请求启用设定值流…' : '正在停止设定值流…', 'pending');
    try {
      const data = await post('/api/control/' + action);
      systemLog.update('control', data);
      renderLanding(data);
      workspace.show('controlFeedback', starting ? '启用请求已处理，当前状态见上方。' : '设定值流已停止。', 'ok');
    } catch (error) {
      workspace.show('controlFeedback', error.message, 'error');
    } finally {
      controlPending = false;
      workspace.busy(button, false);
      updateControlButtons();
    }
  };
}
pollLanding();

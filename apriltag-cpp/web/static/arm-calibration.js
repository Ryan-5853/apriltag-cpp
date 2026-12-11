(() => {
  const panel = document.getElementById('panel-arm-calibration');
  const start = document.getElementById('calibration-start');
  const stop = document.getElementById('calibration-stop');
  const content = document.getElementById('calibration-content');
  const status = document.getElementById('calibration-status');
  const feedback = document.getElementById('calibration-error');
  const endpoint = '/api/arm/calibration';
  let running = null;
  let pending = false;
  let timer;

  function render() {
    status.textContent = running === null ? '状态未知' : running ? '运行中' : '已停止';
    status.dataset.tone = running ? 'ok' : 'pending';
    start.disabled = pending || running === true;
    stop.disabled = pending || running === false;
    content.hidden = panel.hidden || !running;
    if (content.hidden) {
      content.replaceChildren();
    } else if (!content.firstChild) {
      const frame = document.createElement('iframe');
      frame.title = '机械臂标定工作台';
      frame.src = '/arm-calibration/';
      content.append(frame);
    }
  }

  async function update(action) {
    if (pending || panel.hidden) return;
    clearTimeout(timer);
    pending = true;
    if (action) feedback.textContent = '';
    render();
    try {
      const response = await fetch(action ? endpoint + '/' + action : endpoint,
        action ? {method: 'POST'} : {cache: 'no-store'});
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || '无法读取标定服务状态');
      running = result.running;
    } catch (error) {
      feedback.textContent = error.message;
    } finally {
      pending = false;
      render();
      if (running && !panel.hidden) timer = setTimeout(() => update(), 3000);
    }
  }

  function onWorkspaceChange() {
    clearTimeout(timer);
    if (panel.hidden) {
      render();
      return;
    }
    running = null;
    update();
  }

  start.addEventListener('click', () => update('start'));
  stop.addEventListener('click', () => update('stop'));
  document.addEventListener('workspacechange', onWorkspaceChange);
  onWorkspaceChange();
})();

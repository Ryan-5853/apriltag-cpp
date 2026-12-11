'use strict';

(() => {
  const get = (id) => document.getElementById(`workflow-${id}`);
  const select = get('instance');
  const file = get('file');
  const form = get('create');
  const name = get('name');
  const status = get('status');
  const create = form.querySelector('button');
  let arm;
  let running = false;
  let message = '';
  let failed = false;
  let optionKey;

  function render() {
    const workflow = arm?.workflow;
    if (workflow) {
      const encoded = JSON.stringify(workflow.instances);
      if (encoded !== optionKey) {
        const selected = select.value;
        select.replaceChildren(...workflow.instances.map(({ id, name }) => new Option(name, id)));
        select.value = workflow.instances.some(({ id }) => id === selected) ? selected : workflow.active;
        optionKey = encoded;
      }
    }
    const disabled = !workflow || running;
    const connected = Boolean(arm?.session);
    const activeTask = Boolean(arm?.spatial_busy || arm?.draft);
    select.disabled = get('import').disabled = create.disabled = name.disabled = disabled;
    get('switch').disabled = disabled || connected || activeTask || select.value === workflow.active;
    get('export').disabled = disabled || activeTask;
    const activeName = workflow?.instances.find(({ id }) => id === workflow.active)?.name;
    status.dataset.error = String(failed);
    status.textContent = [activeName && `当前实例 ${activeName}`, message ||
      (activeTask ? '结束当前任务后可导出。' : connected ? '断开串口后可切换实例。' : '')].filter(Boolean).join(' · ');
  }

  async function run(action) {
    if (running || !arm?.workflow) return;
    running = true;
    failed = false;
    message = '';
    render();
    try {
      await action(arm.workflow);
    } catch (error) {
      message = error.message;
      failed = true;
    } finally {
      running = false;
      render();
    }
  }

  async function readResponse(response) {
    if (!response.ok) {
      const payload = await response.json();
      throw new Error(payload.error || '工作流操作失败');
    }
    return response;
  }

  async function selectAdded(result) {
    await updateState();
    select.value = result.added;
    message = '已加入实例列表，可以切换后继续标定。';
  }

  form.onsubmit = (event) => {
    event.preventDefault();
    run(async () => {
      const result = await request('workflows/create', { name: name.value });
      name.value = '';
      await selectAdded(result);
    });
  };
  select.onchange = render;
  get('switch').onclick = () => run(async () => {
    await request('workflows/select', { id: select.value });
    window.location.reload();
  });
  get('export').onclick = () => run(async (workflow) => {
    const response = await readResponse(await fetch('api/workflows/export', {
      headers: { 'X-Workflow-Epoch': workflow.epoch },
    }));
    const url = URL.createObjectURL(await response.blob());
    const link = document.createElement('a');
    const active = workflow.instances.find(({ id }) => id === workflow.active);
    link.href = url;
    link.download = `${active.name.replace(/[<>:"/\\|?*]/g, '_')}.calibration.json`;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
    message = '已下载当前工作流。';
  });
  get('import').onclick = () => file.click();
  file.onchange = () => {
    const selected = file.files[0];
    file.value = '';
    if (!selected) return;
    run(async (workflow) => {
      const response = await readResponse(await fetch('api/workflows/import', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json', 'X-Workflow-Epoch': workflow.epoch },
        body: selected,
      }));
      await selectAdded(await response.json());
    });
  };
  window.addEventListener('arm-state-updated', (event) => {
    arm = event.detail;
    render();
  });
})();

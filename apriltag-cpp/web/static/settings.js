const configuration = (() => {
  let loaded = false, locked = false, pending = false;
  const camera = document.getElementById('settings');
  const control = document.getElementById('controlSettings');
  const numbers = [
    'camera_index', 'width', 'height', 'fps', 'fx', 'fy', 'cx', 'cy',
    'quad_decimate', 'detector_threads', 'detection_workers', 'detection_timeout_ms',
    'jpeg_quality', 'preview_fps', 'preview_overlay_timeout_ms', 'roi_full_scan_interval',
    'roi_margin_scale', 'exposure_us', 'highlight_compensation'
  ];
  const toggles = ['calibrated', 'roi_enabled', 'background_discovery', 'highlight_mode'];
  const choices = ['capture_format', 'exposure_mode', 'exposure_dynamic_framerate'];
  const calibrationFields = ['width', 'height', 'fx', 'fy', 'cx', 'cy', 'distortion'];

  function fillCamera(config) {
    for (const key of [...numbers, ...choices]) {
      if (key in config) camera.elements[key].value = config[key];
    }
    for (const key of toggles) {
      if (key in config) camera.elements[key].checked = config[key];
    }
    if ('tag_size_m' in config) camera.elements.tag_size_mm.value = config.tag_size_m * 1000;
    if ('distortion' in config) camera.elements.distortion.value = config.distortion.join(', ');
  }

  function readCamera() {
    const config = {};
    for (const key of numbers) config[key] = Number(camera.elements[key].value);
    for (const key of toggles) config[key] = camera.elements[key].checked;
    for (const key of choices) config[key] = camera.elements[key].value;
    config.tag_size_m = Number(camera.elements.tag_size_mm.value) / 1000;
    config.distortion = readVector(camera.elements.distortion, 5, '畸变系数');
    return config;
  }

  const editors = [
    {form:camera, message:'formMessage', fill:fillCamera, read:readCamera},
    {form:control, message:'controlFormMessage', fill:config => fillLanding(config.landing), read:readLanding, key:'landing'}
  ];

  function fields(form) {
    return [...form.querySelectorAll('input:not([type="file"]), select')];
  }

  function signature(form) {
    return JSON.stringify(fields(form).map(input => input.type === 'checkbox' ? input.checked : input.value));
  }

  function refresh() {
    for (const editor of editors) {
      const modified = loaded && signature(editor.form) !== editor.savedSignature;
      editor.save.disabled = !modified || locked || pending;
      editor.discard.disabled = !modified || pending;
      editor.inputs.disabled = !loaded || pending;
      const notice = editor.notice;
      if (!loaded) workspace.show(editor.message, '正在读取板卡参数…', 'pending');
      else if (locked && modified && !pending) workspace.show(editor.message, '性能测试进行中，结束后可保存修改。', 'warning');
      else if (notice) workspace.show(editor.message, notice.text, notice.tone);
      else workspace.show(editor.message, modified ? '有未保存的修改' : '参数与上次读取一致', modified ? 'warning' : '');
    }
  }

  function setSaved(editor, config) {
    editor.fill(config);
    editor.saved = config;
    editor.savedSignature = signature(editor.form);
    editor.savedValues = editor.read();
  }

  for (const editor of editors) {
    const {form} = editor;
    editor.save = form.querySelector('button[type="submit"]');
    editor.discard = form.querySelector('[data-discard]');
    editor.inputs = form.querySelector('[data-config-fields]');
    form.addEventListener('input', event => {
      if (event.target.type === 'file') return;
      event.target.setCustomValidity('');
      editor.notice = null;
      refresh();
    });
    form.addEventListener('invalid', event => {
      const group = event.target.closest('details');
      if (group) group.open = true;
      workspace.show(editor.message, '请检查标记的字段。', 'error');
    }, true);
    editor.discard.addEventListener('click', () => {
      for (const input of fields(form)) input.setCustomValidity('');
      editor.fill(editor.saved);
      editor.notice = {text:'已撤销未保存的修改。', tone:'ok'};
      refresh();
    });
    form.addEventListener('submit', async event => {
      event.preventDefault();
      if (editor.save.disabled) return;
      let changes;
      try {
        changes = Object.fromEntries(Object.entries(editor.read()).filter(([key, value]) =>
          JSON.stringify(value) !== JSON.stringify(editor.savedValues[key])));
      } catch (error) {
        editor.notice = {text:error.message, tone:'error'};
        refresh();
        return;
      }
      if (!Object.keys(changes).length) {
        editor.fill(editor.saved);
        editor.notice = {text:'参数值没有变化。', tone:''};
        refresh();
        return;
      }
      pending = true;
      editor.notice = {text:'正在保存并启动或重连相机…', tone:'pending'};
      workspace.busy(editor.save, true);
      refresh();
      try {
        const result = await post('/api/config', editor.key ? {[editor.key]:changes} : changes);
        setSaved(editor, result.config);
        editor.notice = {text:'已保存，相机已连接。设定值流需手动重新启用。', tone:'ok'};
      } catch (error) {
        editor.notice = {text:'保存失败：' + error.message, tone:'error'};
      } finally {
        pending = false;
        workspace.busy(editor.save, false);
        refresh();
      }
    });
  }

  document.getElementById('calibration').addEventListener('change', async event => {
    const input = event.target, file = input.files[0];
    if (!file) return;
    const editor = editors[0];
    try {
      const data = JSON.parse(await file.text());
      if (pending) return;
      const imported = {};
      for (const key of calibrationFields) {
        if (!(key in data)) throw Error('缺少 ' + key);
        imported[key] = data[key];
      }
      const values = imported.distortion;
      if (!Array.isArray(values) || values.length !== 5 || !values.every(Number.isFinite)) {
        throw Error('需要 5 个有效畸变系数');
      }
      if (!calibrationFields.slice(0, -1).every(key => Number.isFinite(imported[key]))) throw Error('相机内参应为数字');
      fillCamera(imported);
      for (const field of fields(camera)) field.setCustomValidity('');
      camera.elements.calibrated.checked = true;
      editor.notice = {text:'已载入 ' + file.name + '，保存后生效。', tone:'ok'};
    } catch (error) {
      editor.notice = {text:'导入失败：' + error.message, tone:'error'};
    } finally {
      input.value = '';
      refresh();
    }
  });

  return {
    load(config) {
      if (loaded || !config) return;
      for (const editor of editors) setSaved(editor, config);
      loaded = true;
      refresh();
    },
    lock(value) {
      if (locked === value) return;
      locked = value;
      refresh();
    }
  };
})();

function readVector(input, length, name) {
  const values = input.value.split(',').map(value => value.trim() === '' ? NaN : Number(value));
  if (values.length !== length || !values.every(Number.isFinite)) {
    const message = name + '需要 ' + length + ' 个有效数字，以逗号分隔。';
    input.setCustomValidity(message);
    input.reportValidity();
    throw Error(message);
  }
  return values;
}

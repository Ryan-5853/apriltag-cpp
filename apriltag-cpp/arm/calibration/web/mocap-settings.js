'use strict';

if (location.pathname.startsWith('/arm-calibration/')) {
  const panel = document.getElementById('mocap-settings');
  const form = document.getElementById('mocap-form');
  const status = document.getElementById('mocap-status');
  const button = form.querySelector('button');
  const fill = (data) => {
    for (const key of ['url', 'arm', 'target']) form.elements.namedItem(key).value = data[key];
  };
  panel.hidden = false;
  button.disabled = true;
  request('mocap').then(fill).catch(error => {
    status.textContent = error.message;
  }).finally(() => { button.disabled = false; });

  form.addEventListener('submit', async event => {
    event.preventDefault();
    button.disabled = true;
    try {
      fill(await request('mocap', Object.fromEntries(new FormData(form))));
      status.textContent = '动捕设置已保存';
    } catch (error) {
      status.textContent = error.message;
    } finally {
      button.disabled = false;
    }
  });
}

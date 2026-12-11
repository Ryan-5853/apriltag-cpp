const systemLog = (() => {
  const start = document.getElementById('systemLogStart');
  const stop = document.getElementById('systemLogStop');
  const download = document.getElementById('systemLogDownload');
  const status = document.getElementById('systemLogStatus');
  const latest = new Map();
  const subscribers = new Set();
  const format = 'application/x-ndjson';
  let session = null;

  function append(record) {
    const line = JSON.stringify(record) + '\n';
    session.lines.push(line);
    session.characters += line.length;
    if (session.characters >= 256 * 1024) flush();
    session.count++;
  }

  function flush() {
    if (!session.lines.length) return;
    session.chunks.push(new Blob(session.lines, {type:format}));
    session.lines = [];
    session.characters = 0;
  }

  function update(source, data, sequence) {
    const record = {time:new Date().toISOString(), source, data, sequence};
    latest.set(source, record);
    if (session) append(record);
    for (const subscriber of subscribers) subscriber(record);
  }

  function error(source, message) {
    const record = {time:new Date().toISOString(), source, error:message};
    latest.set(source, record);
    if (session) append(record);
    for (const subscriber of subscribers) subscriber(record);
  }

  function event(source, data) {
    if (session) append({time:new Date().toISOString(), source, data});
  }

  function confirmLeave(event) {
    event.preventDefault();
    event.returnValue = true;
  }

  start.onclick = () => {
    if (session) return;
    const started = new Date().toISOString();
    session = {started, lines:[], chunks:[], count:0, characters:0};
    append({time:started, source:'recording', event:'start', schema_version:1, board:location.origin});
    for (const record of latest.values()) append({...record, initial:true});
    start.disabled = true;
    stop.disabled = false;
    workspace.activity('日志记录中', true);
    workspace.show(status.id, '正在记录系统状态。请保持页面打开。', 'pending');
    window.addEventListener('beforeunload', confirmLeave);
  };

  stop.onclick = () => {
    if (!session) return;
    append({time:new Date().toISOString(), source:'recording', event:'stop'});
    flush();
    const file = new Blob(session.chunks, {type:format});
    const name = `apriltag-system-${session.started.replace(/[:.]/g, '-')}.jsonl`;
    if (!download.hidden) URL.revokeObjectURL(download.href);
    download.href = URL.createObjectURL(file);
    download.download = name;
    download.hidden = false;
    workspace.activity('日志记录中', false);
    workspace.show(status.id, `已生成 ${session.count.toLocaleString()} 条记录，已请求浏览器下载。`, 'ok');
    session = null;
    start.disabled = false;
    stop.disabled = true;
    window.removeEventListener('beforeunload', confirmLeave);
    download.click();
  };

  function subscribe(callback) {
    subscribers.add(callback);
    return () => subscribers.delete(callback);
  }

  return {update, error, event, subscribe};
})();

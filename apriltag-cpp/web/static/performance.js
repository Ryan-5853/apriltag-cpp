(() => {
  const byId = id => document.getElementById(id);
  const start = byId('perfStart'), stop = byId('perfStop'), duration = byId('perfDuration');
  const reasons = {completed:'已完成', manual:'已手动结束', camera_stopped:'摄像头停止，测试已结束',
    camera_error:'摄像头异常，测试已结束', sample_limit:'已达到样本上限'};
  const columns = ['count','min','max','mean','p50','p90','p95','p99','p999','stddev'];
  let busy = false, revision = 0, latest;
  function render(report) {
    latest = report;
    const running = report.state === 'running';
    start.disabled = busy || running;
    stop.disabled = busy || !running;
    duration.disabled = running;
    // Configuration stays fixed for one test, including when another browser starts it.
    configuration.lock(running);
    workspace.activity('性能测试中', running);
    for (const kind of ['json','csv']) byId('perf'+kind).hidden = !report.stats_ready;
    if (report.state === 'idle') {
      workspace.show('perfStatus', '待开始');
      return;
    }
    byId('perfProgress').max = report.duration_s;
    byId('perfProgress').value = report.elapsed_s;
    const counts = report.sample_counts, fps = report.observed_fps;
    workspace.show('perfStatus', `${running ? '测试中' : (reasons[report.reason] || '已结束')} · ${report.elapsed_s.toFixed(1)} / ${report.duration_s} 秒 · 采集 ${counts.capture} 帧 / ${fps.capture.toFixed(1)} FPS · 检测 ${counts.detection} 帧 / ${fps.detection.toFixed(1)} FPS · 输出 ${counts.output} 帧 / ${fps.output.toFixed(1)} FPS · 预览 ${counts.preview} 帧 / ${fps.preview.toFixed(1)} FPS`, running ? 'pending' : 'ok');
    const grouped = Object.entries(report.statistics_by_scan || {}).filter(([,v]) => v.detector_ms).map(([mode,v]) => `${mode}: ${v.detector_ms.count}帧 / P99 ${v.detector_ms.p99.toFixed(3)} / 最大 ${v.detector_ms.max.toFixed(3)} ms`).join('；');
    byId('perfScene').textContent = running ? '正在逐帧采样，结束后在独立 Web 进程计算分位数。' : `含 Tag 的检测帧 ${report.tagged_frames} · 前台全图 ${report.scan_counts.full || 0} · 局部 ${report.scan_counts.roi || 0} · 回退 ${report.scan_counts.fallback || 0} · 后台全图 ${counts.discovery || 0} 帧 · ${grouped} · ROI 原因 ${JSON.stringify(report.roi_reason_counts || {})} · 驱动时间戳 ${JSON.stringify(report.timestamp_sources || {})} · 开始时间 ${new Date(report.started_at).toLocaleString()}`;
    const body = byId('perfRows');
    body.replaceChildren();
    if (running) { const cell = body.insertRow().insertCell(); cell.colSpan = 11; cell.textContent = '采样中，结束后生成统计…'; }
    for (const key of ['capture_ms','capture_wait_ms','driver_to_dequeue_ms','decode_ms','driver_to_decode_ms','driver_frame_interval_ms','arrival_interval_ms','wait_ms',
      'gray_ms','detector_ms','discovery_ms','pose_ms','detect_ms','output_ms','driver_to_coordinates_ms','driver_to_output_ms',
      'draw_ms','encode_ms','frame_age_ms','preview_frame_age_ms']) {
      const metric = report.metrics[key];
      if (!metric) continue;
      const row = body.insertRow();
      row.insertCell().textContent = metric.label;
      for (const key of columns) {
        const value = metric.statistics?.[key];
        row.insertCell().textContent = value == null ? '—' : key === 'count' ? value : value.toFixed(3);
      }
    }
  }
  async function request(path) {
    const response = await fetch(path, {cache:'no-store', signal:AbortSignal.timeout(3000)});
    const report = await response.json();
    if (!response.ok) throw Error(report.error || '测试请求失败');
    return report;
  }
  async function act(action, data) {
    const starting = action === 'start';
    const button = starting ? start : stop;
    revision++;
    busy = true; start.disabled = stop.disabled = true;
    workspace.busy(button, true);
    workspace.show('perfFeedback', starting ? '正在启动性能测试…' : '正在结束测试…', 'pending');
    try {
      const report = await post('/api/performance/' + action, data);
      systemLog.update('performance', report);
      latest = report;
      workspace.show('perfFeedback', '');
    } catch (error) {
      workspace.show('perfFeedback', error.message, 'error');
    } finally {
      busy = false;
      workspace.busy(button, false);
      if (latest) render(latest);
      else { start.disabled = false; stop.disabled = true; }
    }
  }
  start.onclick = () => {
    if (!duration.reportValidity()) return;
    act('start', {duration_s:Number(duration.value)});
  };
  stop.onclick = () => act('stop', {});
  async function poll() {
    const version = revision;
    try {
      if (!busy) {
        const report = await request('/api/performance');
        if (!busy && version === revision) {
          systemLog.update('performance', report);
          render(report);
        }
      }
    }
    catch (e) {
      if (version !== revision) return;
      systemLog.error('performance', e.message);
      workspace.show('perfStatus', '测试状态暂时不可用，正在重试。', 'error');
    }
    finally { setTimeout(poll, 1000); }
  }
  poll();
})();

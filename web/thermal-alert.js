'use strict';

function showThermalAlert(event) {
  const banner = document.getElementById('thermalAlert');
  if (!event) {
    banner.hidden = true;
    return;
  }
  const labels = {
    warning: '高温预警',
    return: '已触发自动回零',
    disconnect: '已触发紧急失能'
  };
  const advice = {
    warning: '机械臂仍在运行，请留意回零路径',
    return: '请避开运动范围，检查散热后再启动',
    disconnect: '请勿靠近机械臂，检查设备状态'
  };
  const {action, joint, celsius} = event;
  const text = labels[action] + ' · ' + joint + ' 触发时 ' + celsius.toFixed(1) + ' °C · ' + advice[action];
  if (banner.textContent !== text) banner.textContent = text;
  banner.dataset.level = action;
  banner.hidden = false;
}

// Shared by the screen and teaching pages. A new hold has a new token.
// Repeated exit, a stale tab or a dropped HTTP reply must never release a later hold.
function showZeroStatus(controller) {
  const event = controller.zero_event;
  let panel = document.getElementById('zeroStatus');
  if (!event || (event.phase === 'verified' && !controller.running)) {
    if (panel) panel.hidden = true;
    return;
  }
  if (!panel) {
    panel = document.createElement('section');
    panel.id = 'zeroStatus';
    panel.setAttribute('role', 'alert');
    panel.innerHTML = '<strong></strong><p></p><button type="button" hidden>已扶稳，手动失能</button><small></small>';
    document.body.append(panel);
  }
  const button = panel.querySelector('button'), info = panel.querySelector('small');
  const waiting = event.phase === 'holding' && controller.running &&
    !['return','disconnect'].includes(controller.thermal_event?.action);
  const key = [controller.started_at, event.phase, waiting].join('/');
  if (panel.dataset.key === key && !panel.hidden) {
    const detail = panel.querySelector('p');
    if (event.phase === 'checking' && detail.textContent !== event.message) detail.textContent = event.message;
    return;
  }
  panel.hidden = false;
  panel.dataset.key = key;
  panel.dataset.phase = event.phase;
  const titles = {checking:'正在确认六轴零位', verified:'已确认零位稳定',
    holding:'回零未到位 · 电机仍带电', manual:'已请求手动失能', fault:'回零异常', abort:'回零已中止'};
  panel.querySelector('strong').textContent = titles[event.phase];
  panel.querySelector('p').textContent = event.message;
  if (event.phase === 'holding' && !waiting) {
    panel.querySelector('strong').textContent = '回零未确认，请检查设备状态';
    panel.querySelector('p').textContent = '保持已中断，请确认电机状态和硬件急停。';
  }
  info.textContent = '';
  button.hidden = !waiting;
  button.disabled = !waiting;
  button.onclick = async () => {
    if (!waiting || button.disabled || !window.confirm('确认已扶稳机械臂和屏幕？失能后电机将不再提供托力。')) return;
    button.disabled = true;
    try {
      const res = await fetch('/api/robot/release-zero', {method:'POST',
        headers:{'Content-Type':'application/json'}, signal:AbortSignal.timeout(4000),
        body:JSON.stringify({token:event.token,confirm_supported:true})});
      const data = await res.json();
      if (!res.ok) throw Error(data.error || '请求失败');
      if (panel.dataset.key === key) info.textContent = data.message;
    } catch (err) {
      if (panel.dataset.key !== key) return;
      info.textContent = '未确认失能，请保持扶持并检查急停。' + err.message;
      button.disabled = false;
    }
  };
}

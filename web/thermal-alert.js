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

// Status only. The controller verifies feedback and disables autonomously.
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
    panel.innerHTML = '<strong></strong><p></p>';
    document.body.append(panel);
  }
  const titles = {checking:'正在确认六轴零位', verified:'已确认零位稳定',
    protecting:'仍带电 · 正在自动复查', residual:'已停稳 · 回零有残差',
    fault:'回零异常', abort:'回零已中止'};
  const interrupted = !controller.running && ['protecting', 'checking'].includes(event.phase);
  const title = interrupted ? '回零中断，请检查电机状态' : titles[event.phase];
  const detail = interrupted ? '未收到回零结果，请检查硬件急停。' : event.message;
  if (panel.querySelector('strong').textContent !== title) panel.querySelector('strong').textContent = title;
  if (panel.querySelector('p').textContent !== detail) panel.querySelector('p').textContent = detail;
  panel.hidden = false;
}

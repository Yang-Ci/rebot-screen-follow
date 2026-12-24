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

'use strict';

// Active only on the focused controller page. Presses cannot enable the arm.
function bindScreenJog(snapshot) {
  const panel=document.getElementById('jogPanel');
  const hint=panel.querySelector('span');
  const keys={KeyW:panel.querySelector('#keyW'),KeyS:panel.querySelector('#keyS')};
  let held=null, timer=null, lastStamp=0, error='';
  function unavailable(s) {
    const c=s.controller;
    if(!s.online) return '等待网页服务';
    if(!c?.running || !c.screen_follow || c.process_mode!=='follow')return '初始化屏幕跟随后可用';
    if(c.stopping || !c.ready || s.busy)return '等待控制器就绪';
    if(!s.fresh || s.fault)return '等待有效反馈';
    if(!s.following)return '请先点「开始跟随」';
    if(!s.frameAt || performance.now()-s.frameAt>700)return '等待实时画面';
    if(!document.hasFocus() || document.hidden)return '点击画面激活键盘';
    if(document.activeElement?.matches('input,textarea,select,[contenteditable]'))return '请先点击画面退出输入框';
    return '';
  }
  function refresh() {
    const s=snapshot(), reason=unavailable(s);
    panel.hidden=!s.show;
    if(held && (reason || !s.show || held.session!==s.controller?.started_at)) stop();
    panel.classList.toggle('available',!reason);
    hint.textContent=error || reason || (s.limit ? s.limit : held ? '松开停止' : '键盘就绪 · 沿 HOME 方向移动');
  }
  async function send(session,direction) {
    lastStamp=Math.max(Date.now(),lastStamp+1);
    const response=await fetch('/api/robot/screen-jog',{
      method:'POST',headers:{'Content-Type':'application/json'},keepalive:direction===0,
      body:JSON.stringify({direction,started_at:session,stamp:lastStamp}),
      signal:AbortSignal.timeout(350)
    });
    if(!response.ok)throw Error((await response.json()).error || '按键未生效');
  }
  function stop() {
    if(!held)return;
    const previous=held;
    held=null;
    clearInterval(timer);
    keys[previous.code].classList.remove('pressed');
    send(previous.session,0).catch(()=>{if(!held)error='松键未确认，手动指令会自动过期';});
    refresh();
  }
  function heartbeat() {
    refresh();
    if(!held)return;
    const press=held;
    send(press.session,press.code==='KeyW'?1:-1).catch(e=>{
      if(held===press){error=e.message;stop();}
    });
  }
  function codeOf(e) {
    if(e.code==='KeyW' || e.code==='KeyS')return e.code;
    if(!e.code || e.code==='Unidentified'){
      const key=e.key?.toUpperCase();
      if(key==='W'||key==='S')return 'Key'+key;
    }
  }
  window.addEventListener('keydown',e=>{
    const code=codeOf(e);
    if(!code || e.repeat || e.altKey || e.ctrlKey || e.metaKey || e.isComposing ||
       e.target?.closest?.('input,textarea,select,[contenteditable]'))return;
    if(held && held.code!==code){stop();return;}
    const s=snapshot();
    if(held || !s.show)return;
    error='';
    if(unavailable(s)){refresh();return;}
    e.preventDefault();
    held={code,session:s.controller.started_at};
    keys[code].classList.add('pressed');
    timer=setInterval(heartbeat,60);
    heartbeat();
  },true);
  window.addEventListener('keyup',e=>{if(held && codeOf(e)===held.code)stop();},true);
  window.addEventListener('blur',stop);
  window.addEventListener('pagehide',stop);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
  setInterval(refresh,120);
  refresh();
  return stop;
}

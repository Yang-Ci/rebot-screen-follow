'use strict';

// Active only on the focused controller page. Presses cannot enable the arm.
function bindScreenJog(snapshot, {follow, pause}) {
  const panel=document.getElementById('jogPanel');
  const hint=panel.querySelector('span');
  const keys={Digit1:panel.querySelector('#key1'),KeyW:panel.querySelector('#keyW'),KeyS:panel.querySelector('#keyS')};
  let held=null, timer=null, lastStamp=0, error='';
  function unavailable(s, starting=false) {
    const c=s.controller;
    if(!s.online) return '等待网页服务';
    if(!c?.running || !c.screen_follow || c.process_mode!=='follow')return '初始化屏幕跟随后可用';
    if(c.stopping || !c.ready || s.busy)return '等待控制器就绪';
    if(!s.fresh || s.fault)return '等待有效反馈';
    if(!starting && !s.following)return '空格开始跟随';
    if(!s.frameAt || performance.now()-s.frameAt>700)return '等待实时画面';
    if(!document.hasFocus() || document.hidden)return '点击画面激活键盘';
    if(document.activeElement?.matches('input,textarea,select,[contenteditable]'))return '请先点击画面退出输入框';
    return '';
  }
  function refresh() {
    const s=snapshot(), reason=unavailable(s);
    panel.hidden=!s.show;
    if(held && (reason || !s.show || held.session!==s.controller?.started_at))return stop();
    if(held?.code==='Digit1'){
      if(s.mode==='roll_done' || s.mode==='roll_limit'){
        error=s.detail || 'J6 旋转结束';
        return stop();
      }
      if(s.mode==='rolling')held.seen=true;
      else if(held.seen || performance.now()-held.started>1200){
        error='J6 旋转未持续，已停止';
        return stop();
      }
    }
    panel.classList.toggle('available',!reason);
    const rolling=held?.code==='Digit1';
    hint.textContent=reason || error || (rolling ? (held.seen?s.detail:'正在检查 J6 行程') :
      s.mode==='jog_limit' ? s.detail : held ? '松开停止' : '键盘就绪 · 沿 HOME 方向移动');
  }
  async function send(session,direction,begin) {
    lastStamp=Math.max(Date.now(),lastStamp+1);
    const roll=begin!==undefined;
    const response=await fetch(roll?'/api/robot/screen-roll':'/api/robot/screen-jog',{
      method:'POST',headers:{'Content-Type':'application/json'},keepalive:direction===0,
      body:JSON.stringify({direction,begin,started_at:session,stamp:lastStamp}),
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
    const roll=press.code==='Digit1';
    const command=roll?send(press.session,undefined,!press.sent):send(press.session,press.code==='KeyW'?1:-1);
    press.sent=true;
    command.catch(e=>{
      if(held===press){error=e.message;stop();}
    });
  }
  function codeOf(e) {
    if(e.code==='Digit1' || (e.code==='Numpad1' && e.key!=='End'))return 'Digit1';
    if(e.code==='KeyW' || e.code==='KeyS')return e.code;
    if(!e.code || e.code==='Unidentified'){
      const key=e.key?.toUpperCase();
      if(key==='1')return 'Digit1';
      if(key==='W'||key==='S')return 'Key'+key;
    }
  }
  window.addEventListener('keydown',e=>{
    if(e.defaultPrevented || e.altKey || e.ctrlKey || e.metaKey || e.isComposing ||
       document.hidden || !document.hasFocus() ||
       e.target?.closest?.('input,textarea,select,[contenteditable]'))return;
    if(e.code==='Space' || e.key===' '){
      const s=snapshot(), c=s.controller;
      if(!s.show)return;
      // Consume repeats too, so Space cannot scroll or click a focused button.
      e.preventDefault();
      if(e.repeat || e.shiftKey || !s.online || s.busy || !c?.running || !c.ready ||
         c.stopping || !c.screen_follow || c.process_mode!=='follow')return;
      error='';
      stop();
      // Never require a live camera to request a pause.
      if(s.following || !s.fresh){
        if(!pause.disabled)pause.click();
      }else if(!unavailable(s,true) && !follow.disabled){
        follow.click();
      }
      refresh();
      return;
    }
    const code=codeOf(e);
    if(!code || e.repeat || (code==='Digit1' && e.shiftKey))return;
    if(held && (held.code!==code || code==='Digit1')){
      e.preventDefault();
      if(held.code==='Digit1')error='已取消 J6 旋转';
      stop();return;
    }
    const s=snapshot();
    if(held || !s.show)return;
    error='';
    if(unavailable(s)){refresh();return;}
    e.preventDefault();
    held={code,session:s.controller.started_at,started:performance.now()};
    keys[code].classList.add('pressed');
    timer=setInterval(heartbeat,60);
    heartbeat();
  },true);
  window.addEventListener('keyup',e=>{if(held && held.code!=='Digit1' && codeOf(e)===held.code)stop();},true);
  window.addEventListener('blur',stop);
  window.addEventListener('pagehide',stop);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
  setInterval(refresh,120);
  refresh();
  return stop;
}

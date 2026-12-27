'use strict';

// The server reports the sample age and the feedback delay separately.
// Anchor both to the start of the HTTP request so slow responses age out.
function actualFeedbackAt(state, requestedAt) {
  if (!state?.online || state.source !== 'actual' || state.feedback_age_ms == null ||
      state.feedback_age_ms === '' || !Array.isArray(state.joints) ||
      state.joints.length !== 6 || !state.joints.every(Number.isFinite)) return null;
  const age=Number(state.age_s), delay=Number(state.feedback_age_ms);
  if (!(age >= 0 && delay >= 0)) return null;
  const measuredAt=requestedAt-age*1000-delay;
  return performance.now()-measuredAt <= 300 ? measuredAt : null;
}

// Both dashboards share one set of controls, direction codes and lease rules.
const jogDirections = {
  KeyW:      {code:1,  id:'keyW',    key:'W', label:'前进'},
  KeyS:      {code:-1, id:'keyS',    key:'S', label:'后退'},
  ArrowUp:   {code:5,  id:'keyUp',   key:'↑', label:'上升', vertical:true},
  ArrowDown: {code:-5, id:'keyDown', key:'↓', label:'下降', vertical:true}
};

function bindScreenJog(snapshot, {follow, pause}) {
  const panel=document.getElementById('jogPanel');
  const buttons=Object.entries(jogDirections).map(([code,item])=>
    '<button type="button" id="'+item.id+'" aria-keyshortcuts="'+(item.vertical?code:item.key)+
    '" aria-label="按住'+item.label+'" disabled><kbd>'+item.key+'</kbd>'+item.label+'</button>');
  panel.innerHTML='<div class="jog-buttons" role="group" aria-label="手动移动与旋转">'+buttons.join('')+
    '<button type="button" id="key1" aria-keyshortcuts="1" title="J6 旋转 90°，完成后再点返回。旋转中再点可中止。" disabled>'+
    '<kbd>1</kbd><span id="rollLabel">转 90° / 返回</span></button></div>'+
    '<div class="jog-shortcuts"><kbd>空格</kbd> 开始 / 暂停</div>'+
    '<div class="jog-status"><span id="jogHint" role="status"></span><span id="jogRate"></span></div>'+
    '<div id="jogBounds" hidden><dl class="jog-y">'+
    '<div><dt>实测 Y</dt><dd id="yActual"></dd></div><div><dt>指令 Y</dt><dd id="yCommand"></dd></div>'+
    '<div><dt>Y 下限</dt><dd id="yMin"></dd></div><div><dt>下限余量</dt><dd id="yRemaining"></dd></div>'+
    '</dl><div class="jog-caption">单位 mm · 余量取实测与指令中较小的 Y 到下限的距离。</div>'+
    '<div class="jog-caption" id="yTravel" hidden></div></div>';
  const find=id=>panel.querySelector('#'+id);
  const hint=find('jogHint'), rate=find('jogRate'), bounds=find('jogBounds');
  const cells=[find('yActual'),find('yCommand'),find('yMin'),find('yRemaining')];
  const travel=find('yTravel');
  const keys={Digit1:find('key1')}, rollLabel=find('rollLabel');
  const assist=document.getElementById('matchDistance'),distance=document.getElementById('viewDistance');
  let held=null, timer=null, lastStamp=0, error='', lastSession;

  function unavailable(s, starting=false) {
    const c=s.controller;
    if(!s.online)return '等待网页服务';
    if(!c?.running || !c.screen_follow || c.process_mode!=='follow')return '开始跟随后可用';
    if(c.stopping || !c.ready || s.busy)return '等待控制器就绪';
    if(!s.fresh || s.fault)return '等待有效反馈';
    if(!starting && !s.following)return '空格开始跟随';
    if(!s.frameAt || performance.now()-s.frameAt>700)return '等待实时画面';
    if(!document.hasFocus() || document.hidden)return '点击画面激活操作';
    if(document.activeElement?.matches('input,textarea,select,[contenteditable]'))return '请先点击画面退出输入框';
    return '';
  }
  function availableInSession(s, code) {
    if(code==='Assist'){
      const r=s.telemetry;
      return [50,60,70,80,90].includes(Number(distance?.value)) &&
        s.controller?.camera_model==='d435i' && !!r?.face_lock &&
        r.face_id===r.face_lock && r.visible && !r.obs_stale;
    }
    return !jogDirections[code]?.vertical || s.controller?.vertical_jog_enabled===true;
  }
  function displayLimits(s) {
    const c=s.controller;
    const active=c?.running && c.screen_follow && c.process_mode==='follow';
    rate.textContent=active && Number.isFinite(c.jog_speed_cm_s)?'W/S 上限 '+c.jog_speed_cm_s+' cm/s':'';
    bounds.hidden=!active;
    const row=active && s.online && s.fresh && !s.fault && c.ready && !c.stopping?s.telemetry:null;
    const change=row?.y_per_100mm;
    travel.hidden=!Number.isFinite(change);
    travel.textContent=travel.hidden?'':'沿 HOME 前进 10 cm，Y 变化 '+(change>0?'+':'')+change.toFixed(1)+' mm。';
    if(!active)return;
    const values=[row?.y_actual_mm,row?.y_command_mm,row?.y_min_mm,row?.y_remaining_mm];
    cells.forEach((cell,i)=>{cell.textContent=Number.isFinite(values[i])?values[i].toFixed(1):'—';});
    cells[3].classList.toggle('limit',Number.isFinite(values[3]) && values[3]<=0);
  }
  function refresh() {
    const s=snapshot(), reason=unavailable(s);
    panel.hidden=!s.show;
    if(lastSession!==s.controller?.started_at){
      lastSession=s.controller?.started_at;
      error='';
    }
    if(held && (reason || !s.show || held.session!==lastSession || !availableInSession(s,held.code)))return stop();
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
    if(held?.code==='Assist' && s.mode==='distance_stop'){
      error=s.detail || '调距已停止';return stop();
    }
    if(distance)distance.disabled=!!held;
    const rollText=held?.code==='Digit1'?'中止旋转':'转 90° / 返回';
    if(rollLabel.textContent!==rollText)rollLabel.textContent=rollText;
    for(const code of Object.keys(keys)){
      keys[code].disabled=!s.show || !!reason || !availableInSession(s,code);
    }
    displayLimits(s);
    panel.classList.toggle('available',!reason);
    let detail='按住方向键移动，松开停止';
    if(!s.controller?.vertical_jog_enabled)detail='当前会话仅支持 W/S 前后移动';
    if(held?.code==='Digit1')detail=held.seen?(s.detail || 'J6 旋转中'):'正在检查 J6 行程';
    else if(['jog_limit','turn_limit'].includes(s.mode) && s.detail)detail=s.detail;
    else if(held?.code==='Assist')detail=s.detail || '正在确认目标距离';
    else if(held)detail=jogDirections[held.code].label+'中 · 松开停止';
    const next=reason || error || detail;
    if(hint.textContent!==next)hint.textContent=next;
  }
  async function send(session,direction,begin,target_cm) {
    lastStamp=Math.max(Date.now(),lastStamp+1);
    const roll=direction===undefined;
    const response=await fetch(target_cm?'/api/robot/screen-distance':roll?'/api/robot/screen-roll':'/api/robot/screen-jog',{
      method:'POST',headers:{'Content-Type':'application/json'},keepalive:direction===0,
      body:JSON.stringify({direction,begin,target_cm,started_at:session,stamp:lastStamp}),
      signal:AbortSignal.timeout(350)
    });
    if(!response.ok)throw Error((await response.json()).error || '按键未生效');
  }
  function stop() {
    if(!held)return;
    const previous=held, button=keys[previous.code];
    held=null;
    clearInterval(timer);
    button.classList.remove('pressed');
    send(previous.session,0).catch(()=>{
      if(!held && previous.session===lastSession)error='松开未确认，移动指令会自动过期';
    });
    if(previous.pointerId!==undefined && button.hasPointerCapture(previous.pointerId)){
      button.releasePointerCapture(previous.pointerId);
    }
    refresh();
  }
  function heartbeat() {
    refresh();
    if(!held)return;
    const press=held, now=performance.now();
    if(press.sent && now-press.lastSent>=200){
      error='按键指令已过期，请重新按键';
      return stop();
    }
    press.lastSent=now;
    const command=send(press.session,jogDirections[press.code]?.code,!press.sent,press.target);
    press.sent=true;
    command.catch(e=>{
      if(held===press){error=e.message;stop();}
    });
  }
  function start(code,e,pointerId) {
    const s=snapshot();
    if(!s.show)return;
    if(held){
      e.preventDefault();
      // Conflicting inputs cancel the current action. They never take over.
      if(held.code==='Digit1')error='已取消 J6 旋转';
      stop();
      return;
    }
    error='';
    if(unavailable(s) || !availableInSession(s,code)){refresh();return;}
    e.preventDefault();
    const button=keys[code];
    if(pointerId!==undefined){
      try{button.setPointerCapture(pointerId);}
      catch{error='无法确认按住状态，请重新操作';refresh();return;}
    }
    held={code,pointerId,session:s.controller.started_at,started:performance.now()};
    if(code==='Assist')held.target=Number(distance.value);
    button.classList.add('pressed');
    timer=setInterval(heartbeat,60);
    heartbeat();
  }
  function modified(e) {
    return e.altKey || e.ctrlKey || e.metaKey || e.shiftKey;
  }
  // A tap uses the same interruptible lease as 1. Never start a new
  // rotation from an auto-repeated Enter or a modified pointer click.
  keys.Digit1.addEventListener('click',e=>{
    if(!e.defaultPrevented && !modified(e))start('Digit1',e);
  });
  keys.Digit1.addEventListener('keydown',e=>{
    if(e.key==='Enter' && (e.repeat || modified(e)))e.preventDefault();
  });
  const pressButtons=Object.entries(jogDirections).map(([code,item])=>[code,find(item.id)]);
  if(assist && distance)pressButtons.push(['Assist',assist]);
  for(const [code,button] of pressButtons){
    keys[code]=button;
    const owns=e=>held?.code===code && held.pointerId===e.pointerId;
    button.addEventListener('pointerdown',e=>{
      if(e.isPrimary===false){stop();return;}
      if(e.defaultPrevented || e.button!==0 || modified(e))return;
      start(code,e,e.pointerId);
    });
    for(const name of ['pointerup','pointercancel','lostpointercapture']){
      button.addEventListener(name,e=>{if(owns(e))stop();});
    }
    button.addEventListener('pointermove',e=>{
      if(!owns(e))return;
      const r=button.getBoundingClientRect();
      if(e.buttons!==1 || e.clientX<r.left || e.clientX>r.right || e.clientY<r.top || e.clientY>r.bottom)stop();
    });
    button.addEventListener('contextmenu',e=>{e.preventDefault();if(held?.code===code)stop();});
    if(code==='Assist'){
      button.addEventListener('keydown',e=>{
        if(e.key==='Enter' && !e.repeat && !modified(e))start(code,e);
      });
      button.addEventListener('keyup',e=>{if(e.key==='Enter' && held?.code===code)stop();});
      button.addEventListener('blur',()=>{if(held?.code===code && held.pointerId===undefined)stop();});
    }
  }
  function codeOf(e) {
    if(e.code==='Digit1' || (e.code==='Numpad1' && e.key!=='End'))return 'Digit1';
    if(Object.hasOwn(jogDirections,e.code))return e.code;
    if(!e.code || e.code==='Unidentified'){
      if(e.key==='ArrowUp' || e.key==='ArrowDown')return e.key;
      const key=e.key?.toUpperCase();
      if(key==='1')return 'Digit1';
      if(key==='W'||key==='S')return 'Key'+key;
    }
  }
  window.addEventListener('keydown',e=>{
    if(e.defaultPrevented || modified(e) || e.isComposing ||
       document.hidden || !document.hasFocus() ||
       e.target?.closest?.('input,textarea,select,[contenteditable]'))return;
    if(e.code==='Space' || e.key===' '){
      const s=snapshot(), c=s.controller;
      if(!s.show)return;
      // Consume repeats too, so Space cannot scroll or click a focused button.
      e.preventDefault();
      if(e.repeat || !s.online || s.busy || !c?.running || !c.ready ||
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
    if(!code)return;
    if(e.repeat){if(held?.code===code)e.preventDefault();return;}
    start(code,e);
  },true);
  window.addEventListener('keyup',e=>{
    if(held && held.pointerId===undefined && held.code!=='Digit1' && codeOf(e)===held.code)stop();
  },true);
  window.addEventListener('blur',stop);
  window.addEventListener('pagehide',stop);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
  setInterval(refresh,120);
  refresh();
  return stop;
}

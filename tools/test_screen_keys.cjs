const test = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const script = fs.readFileSync(require.resolve('../web/screen-jog.js'), 'utf8');

function page() {
  const events = {}, actions = [], requests = [], timers = new Map();
  const state = {show:true, fresh:true, frameAt:990, online:true, following:false,
    controller:{running:true, ready:true, process_mode:'follow', screen_follow:true, started_at:10,
      vertical_jog_enabled:true, jog_speed_cm_s:6}};
  const nodes={};
  function node(id){
    const classes=new Set();
    return nodes[id]??=( {
      listeners:{},captured:null,
      classList:{add:v=>classes.add(v),remove:v=>classes.delete(v),contains:v=>classes.has(v),
        toggle:(v,on)=>on?classes.add(v):classes.delete(v)},
      querySelector:selector=>node(selector.slice(1)),
      addEventListener(event,fn){this.listeners[event]=fn;},
      setPointerCapture(pointerId){this.captured=pointerId;},
      hasPointerCapture(pointerId){return pointerId===this.captured;},
      releasePointerCapture(pointerId){assert.equal(pointerId,this.captured);this.captured=null;},
      getBoundingClientRect(){return {left:0,right:100,top:0,bottom:50};}
    });
  }
  function pointer(id,event,attrs={}){
    const button=node(id);
    button.listeners[event]({pointerId:1,button:0,buttons:1,isPrimary:true,clientX:50,clientY:25,
      preventDefault(){},...attrs});
  }
  const document = {getElementById:node, hasFocus:()=>true, addEventListener:(event,fn)=>{events[event]=fn;}};
  const context = {document,window:{addEventListener:(event,fn)=>{events[event]=fn;}},
    AbortSignal,performance:{now:()=>1000},setInterval(fn,ms){timers.set(ms,fn);return ms;},clearInterval(ms){timers.delete(ms);},
    fetch:async (url,opts)=>{const body=JSON.parse(opts.body);requests.push(body);actions.push([url,body.direction??body.begin]);return {ok:true};}};
  vm.runInNewContext(script, context);
  const follow = {click:()=>actions.push('follow')}, pause = {click:()=>actions.push('pause')};
  context.bindScreenJog(()=>state,{follow,pause});
  function key(code, attrs={}) {
    let prevented = false;
    events.keydown({code,preventDefault:()=>{prevented=true;}, ...attrs});
    return prevented;
  }
  return {key,state,document,actions,follow,pause,events,panel:node('jogHint'),timers,requests,context,node,pointer};
}

test('Space toggles the active screen once and cancels W before pause', ()=>{
  const {key,state,actions,events}=page();
  assert(key('Space'));
  assert(key('Space',{repeat:true}));
  assert.deepEqual(actions,['follow']);
  state.following=true;
  key('KeyW');
  key('Space');
  events.keyup({code:'KeyW'});
  assert.deepEqual(actions,['follow',['/api/robot/screen-jog',1],['/api/robot/screen-jog',0],'pause']);
});

test('background, input, repeat and modified keys never start the screen', ()=>{
  const {key,document,actions}=page();
  for(const code of ['Space','KeyW','KeyS','ArrowUp','ArrowDown','Digit1','Numpad1']){
    for(const attrs of [{ctrlKey:true},{altKey:true},{metaKey:true},{repeat:true},
        {isComposing:true},{target:{closest:()=>true}}])key(code,attrs);
    document.hidden=true;key(code);document.hidden=false;
    document.hasFocus=()=>false;key(code);document.hasFocus=()=>true;
  }
  assert.deepEqual(actions,[]);
});

test('Space cannot initialize, restart a stopping arm, or start from stale feedback', ()=>{
  for(const patch of [{running:false},{ready:false},{stopping:true},{process_mode:'gravity'},{screen_follow:false}]){
    const {state,key,actions}=page();
    Object.assign(state.controller,patch);
    key('Space');
    assert.deepEqual(actions,[]);
  }
  const {state,key,actions,follow}=page();
  follow.disabled=true;key('Space');
  follow.disabled=false;state.frameAt=100;key('Space');
  state.frameAt=950;state.fault=true;key('Space');
  assert.deepEqual(actions,[]);
  state.frameAt=0;state.following=true;key('Space');
  assert.deepEqual(actions,['pause']);
});

test('1 starts once, keyup leaves it running, blur cancels the lease', ()=>{
  const {key,state,events,actions,timers}=page();
  key('Digit1');
  assert.deepEqual(actions,[]);
  state.following=true;
  key('Digit1');key('Digit1',{repeat:true});
  events.keyup({code:'Digit1'});
  state.mode='rolling';timers.get(60)();
  events.blur();
  assert(!timers.has(60));
  assert.deepEqual(actions,[['/api/robot/screen-roll',true],['/api/robot/screen-roll',false],
    ['/api/robot/screen-jog',0]]);
});

test('J6 limit is visible after telemetry returns to hold and never retries', ()=>{
  const {key,state,panel,timers,actions}=page();
  state.following=true;
  key('Numpad1',{key:'1'});
  state.mode='roll_limit';state.detail='J6 超限，未执行';timers.get(60)();
  state.mode='hold';state.detail='';timers.get(120)();
  assert.equal(panel.textContent,'J6 超限，未执行');
  assert.deepEqual(actions,[['/api/robot/screen-roll',true],['/api/robot/screen-jog',0]]);
});

test('a second 1 or Space interrupts rotation and cannot initiate a second turn', ()=>{
  for(const code of ['Digit1','Space']){
    const {key,state,actions}=page();
    state.following=true;
    key('Digit1');key(code);
    assert.deepEqual(actions.slice(0,2),[['/api/robot/screen-roll',true],['/api/robot/screen-jog',0]]);
    assert.deepEqual(actions.slice(2),code==='Space'?['pause']:[]);
  }
});

test('direction keys start once, renew, and release on a session change', ()=>{
  for(const [code,direction] of [['KeyW',1],['KeyS',-1],['ArrowUp',5],['ArrowDown',-5]]){
    const {key,state,timers,requests}=page();
    state.following=true;
    key(code);
    timers.get(60)();
    state.controller.started_at=11;
    timers.get(60)();
    assert(!timers.has(60));
    assert.deepEqual(requests.map(r=>[r.direction,r.begin,r.started_at]),[
      [direction,true,10],[direction,false,10],[0,undefined,10]]);
  }
});

test('missing feedback blocks movement but Space may still pause', ()=>{
  const {key,state,actions}=page();
  state.following=true;
  state.fresh=false;
  state.fault=true;
  key('KeyW');key('KeyS');key('Digit1');key('Space');
  assert.deepEqual(actions,['pause']);
});

test('turn limit displays the guard reason', ()=>{
  const {state,panel,timers}=page();
  state.following=true;
  state.mode='turn_limit';state.detail='达到 J6 上限';
  timers.get(120)();
  assert.equal(panel.textContent,state.detail);
});

test('the six measured joints age from request start, not HTTP completion', ()=>{
  const {context}=page();
  const state={online:true,source:'actual',age_s:.10,feedback_age_ms:'20',joints:[0,0,0,0,0,0]};
  assert.equal(context.actualFeedbackAt(state,950),830);
  assert.equal(context.actualFeedbackAt(state,800),null);
  for(const patch of [{feedback_age_ms:''},{feedback_age_ms:'-1'},{age_s:NaN},
                       {joints:[0,0,0,0,0]},{source:'command'},{online:false}]){
    assert.equal(context.actualFeedbackAt({...state,...patch},950),null);
  }
});

test('a stalled tab releases the old command instead of renewing it', ()=>{
  const {key,state,timers,requests,context}=page();
  state.following=true;
  key('KeyW');
  context.performance.now=()=>1250;
  timers.get(60)();
  assert(!timers.has(60));
  assert.deepEqual(requests.map(r=>r.direction),[1,0]);
});

test('all four screen buttons require an active session and a captured pointer', ()=>{
  for(const [id,direction] of [['keyW',1],['keyS',-1],['keyUp',5],['keyDown',-5]]){
    const {state,pointer,node,timers,requests}=page();
    assert(node(id).disabled);
    pointer(id,'pointerdown');
    assert.deepEqual(requests,[]);
    state.following=true;timers.get(120)();
    assert(!node(id).disabled);
    pointer(id,'pointerdown');
    assert.equal(node(id).captured,1);
    assert(node(id).classList.contains('pressed'));
    timers.get(60)();
    pointer(id,'pointerup',{pointerId:2});
    assert(timers.has(60));
    pointer(id,'pointerup');
    assert(!timers.has(60));
    assert(!node(id).classList.contains('pressed'));
    assert.equal(node(id).captured,null);
    assert.deepEqual(requests.map(r=>[r.direction,r.begin]),[[direction,true],[direction,false],[0,undefined]]);
  }
});

test('a failed pointer capture never starts motion', ()=>{
  const {state,pointer,node,requests}=page();
  state.following=true;
  node('keyUp').setPointerCapture=()=>{throw Error('inactive pointer');};
  pointer('keyUp','pointerdown');
  assert.deepEqual(requests,[]);
});

test('capture loss, cancellation, drag-off and button release all stop a pointer jog', ()=>{
  for(const [event,attrs] of [['lostpointercapture'],['pointercancel'],['pointermove',{clientX:101}],
                              ['pointermove',{buttons:0}],['contextmenu']]){
    const {state,pointer,requests,timers}=page();
    state.following=true;
    pointer('keyUp','pointerdown');
    pointer('keyUp','pointermove');
    pointer('keyUp',event,attrs);
    pointer('keyUp','pointerup');
    assert.deepEqual(requests.map(r=>r.direction),[5,0]);
    assert(!timers.has(60));
  }
});

test('safety gates cancel held movement without restarting it when restored', ()=>{
  for(const lost of ['feedback','focus','camera','hidden','session','pause','busy','pagehide','upgrade']){
    const {state,pointer,requests,timers,document,events}=page();
    state.following=true;
    pointer('keyDown','pointerdown');
    if(lost==='feedback')state.fault=true;
    if(lost==='focus')events.blur();
    if(lost==='camera')state.frameAt=0;
    if(lost==='hidden'){document.hidden=true;events.visibilitychange();}
    if(lost==='session')state.controller.started_at=50;
    if(lost==='pause')state.following=false;
    if(lost==='busy')state.busy=true;
    if(lost==='pagehide')events.pagehide();
    if(lost==='upgrade')state.controller.vertical_jog_enabled=false;
    timers.get(120)();
    assert(!timers.has(60));
    Object.assign(state,{fault:false,following:true,frameAt:990,busy:false});
    document.hidden=false;state.controller.vertical_jog_enabled=true;
    timers.get(120)();
    assert.deepEqual(requests.map(r=>[r.direction,r.started_at]),[[-5,10],[0,10]]);
  }
});

test('second pointer or conflicting key cancels the first direction', ()=>{
  for(const next of ['pointer','key','secondary']){
    const {state,pointer,key,requests}=page();
    state.following=true;
    pointer('keyW','pointerdown');
    if(next==='key')key('ArrowUp');
    else pointer('keyDown','pointerdown',{pointerId:2,isPrimary:next!=='secondary'});
    assert.deepEqual(requests.map(r=>r.direction),[1,0]);
  }
});

test('older workers retain W/S and cannot receive vertical jogs', ()=>{
  const {state,pointer,key,node,timers,requests}=page();
  state.following=true;
  delete state.controller.vertical_jog_enabled;
  delete state.controller.jog_speed_cm_s;
  timers.get(120)();
  assert(node('keyUp').disabled && node('keyDown').disabled);
  assert.equal(node('jogRate').textContent,'');
  pointer('keyDown','pointerdown');key('ArrowUp');key('KeyW');
  assert.deepEqual(requests.map(r=>r.direction),[1]);
});

test('Y clearance and W/S speed use measured session data and clear stale values', ()=>{
  const {state,node,timers}=page();
  state.telemetry={y_actual_mm:-4.56,y_command_mm:-5.67,y_min_mm:-80,y_remaining_mm:74.33};
  timers.get(120)();
  assert.equal(node('yActual').textContent,'-4.6');
  assert.equal(node('yCommand').textContent,'-5.7');
  assert.equal(node('yMin').textContent,'-80.0');
  assert.equal(node('yRemaining').textContent,'74.3');
  assert.equal(node('jogRate').textContent,'W/S 上限 6 cm/s');
  state.telemetry.y_remaining_mm=0;timers.get(120)();
  assert(node('yRemaining').classList.contains('limit'));
  state.fresh=false;timers.get(120)();
  assert.equal(node('yActual').textContent,'—');
  assert.equal(node('yRemaining').textContent,'—');
  state.fresh=true;state.telemetry={};timers.get(120)();
  assert.equal(node('yMin').textContent,'—');
});

test('signed Y change per 10 cm forward is only visible with fresh feedback', ()=>{
  const {state,node,timers}=page();
  state.telemetry={y_per_100mm:-73.14};
  timers.get(120)();
  assert.equal(node('yTravel').textContent,'沿 HOME 前进 10 cm，Y 变化 -73.1 mm。');
  state.telemetry.y_per_100mm=12.8;timers.get(120)();
  assert.equal(node('yTravel').textContent,'沿 HOME 前进 10 cm，Y 变化 +12.8 mm。');
  for(const patch of [{fault:true},{fresh:false},{telemetry:{}},{telemetry:{y_per_100mm:NaN}}]){
    Object.assign(state,{fault:false,fresh:true,telemetry:{y_per_100mm:1}},patch);
    timers.get(120)();
    assert(node('yTravel').hidden);
    assert.equal(node('yTravel').textContent,'');
  }
});

test('rotation button shares the keyboard lease, cancels on tap and ignores stale input', ()=>{
  const {node,pointer,state,actions,timers}=page();
  const roll=node('key1');
  assert(roll.disabled);
  pointer('key1','click');
  assert.deepEqual(actions,[]);
  state.following=true;
  timers.get(120)();
  assert(!roll.disabled);
  pointer('key1','click',{shiftKey:true});
  pointer('key1','click');
  assert.equal(node('rollLabel').textContent,'中止旋转');
  assert(roll.classList.contains('pressed'));
  pointer('key1','click');
  assert.equal(node('rollLabel').textContent,'转 90° / 返回');
  assert(!timers.has(60));
  state.fresh=false;
  pointer('key1','click');
  assert(roll.disabled);
  assert.deepEqual(actions,[['/api/robot/screen-roll',true],['/api/robot/screen-jog',0]]);
});

test('mirrored landscape, portrait and letterbox hit tests select only one visible box',()=>{
  const {faceAtPoint}=require('../web/screen-insights.js');
  const rect={left:30,top:50,width:640,height:640},box=[7,.75,.25,.1,.1];
  const upright=[[190,250],[470,210],[510,490],[230,530]];
  for(let turns=0;turns<4;turns++){
    const [x,y]=upright[turns];
    assert.equal(faceAtPoint(rect,x,y,{turns,boxes:[box]}),7);
    assert.equal(faceAtPoint(rect,x,y,{turns,boxes:[box,box]}),null);
    assert.equal(faceAtPoint(rect,40,60,{turns,boxes:[[7,0,0,1,1]]}),null);
  }
  assert.equal(faceAtPoint(rect,200,200,null),null);
  assert.equal(faceAtPoint(rect,200,200,{turns:4,boxes:[box]}),null);
});

test('face menu follows the mirrored visible order at all four J6 orientations',()=>{
  const {faceOrder}=require('../web/screen-insights.js');
  const boxes=[[5,.15,.25],[2,.5,.8],[9,.8,.4]];
  [[9,2,5],[2,9,5],[5,2,9],[5,9,2]].forEach((expected,turns)=>{
    assert.deepEqual(faceOrder({turns,boxes}),expected);
  });
  assert.deepEqual(faceOrder({boxes:[[3,.5,.8],[8,.5,.1]]}),[8,3]);
  assert.deepEqual(boxes.map(b=>b[0]),[5,2,9]);
});

test('assist requires a locked D435i face, valid target and continued press',()=>{
  const {state,node,pointer,actions,requests,timers,events}=page();
  state.following=true;
  state.controller.camera_model='d435i';
  state.telemetry={face_id:9,face_lock:0,visible:true,obs_stale:0};
  const press=()=>pointer('matchDistance','pointerdown');
  node('viewDistance').value='70';press();
  state.telemetry.face_lock=9;node('viewDistance').value='0';press();
  node('viewDistance').value='70';state.telemetry.obs_stale=1;press();
  state.telemetry.obs_stale=0;state.controller.camera_model='gemini336';press();
  assert.equal(actions.length,0);
  state.controller.camera_model='d435i';press();
  assert.deepEqual(actions,[['/api/robot/screen-distance',true]]);
  assert.equal(requests[0].target_cm,70);
  timers.get(60)();
  assert.deepEqual(actions.at(-1),['/api/robot/screen-distance',false]);
  state.telemetry.visible=false;timers.get(60)();
  assert.deepEqual(actions.at(-1),['/api/robot/screen-jog',0]);
  assert.equal(timers.has(60),false);
  state.telemetry.visible=true;press();events.blur();
  assert.deepEqual(actions.at(-1),['/api/robot/screen-jog',0]);
});

const test = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const script = fs.readFileSync(require.resolve('../web/screen-jog.js'), 'utf8');

function page() {
  const events = {}, actions = [], timers = new Map();
  const state = {show:true, fresh:true, frameAt:990, online:true, following:false,
    controller:{running:true, ready:true, process_mode:'follow', screen_follow:true, started_at:10}};
  const panel = {querySelector:()=>panel, classList:{add(){},remove(){},toggle(){}}};
  const document = {getElementById:()=>panel, hasFocus:()=>true, addEventListener(){}};
  const context = {document,window:{addEventListener:(event,fn)=>{events[event]=fn;}},
    AbortSignal,performance:{now:()=>1000},setInterval(fn,ms){timers.set(ms,fn);return ms;},clearInterval(ms){timers.delete(ms);},
    fetch:async (url,opts)=>{const body=JSON.parse(opts.body);actions.push([url,body.direction??body.begin]);return {ok:true};}};
  vm.runInNewContext(script, context);
  const follow = {click:()=>actions.push('follow')}, pause = {click:()=>actions.push('pause')};
  context.bindScreenJog(()=>state,{follow,pause});
  function key(code, attrs={}) {
    let prevented = false;
    events.keydown({code,preventDefault:()=>{prevented=true;}, ...attrs});
    return prevented;
  }
  return {key,state,document,actions,follow,pause,events,panel,timers};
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
  for(const code of ['Space','KeyW','Digit1','Numpad1']){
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

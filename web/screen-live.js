'use strict';
const $=id=>document.getElementById(id);
const canvas=document.querySelector('#view canvas'), ctx=canvas.getContext('2d');
const arm=createScreenArm($('scene'),.44), rad=Math.PI/180;
const joints=arm.pose.map((_,i)=>{
  const cell=document.createElement('div'), value=document.createElement('b');
  value.textContent='—';cell.append('J'+(i+1),value);$('joints').append(cell);return value;
});
let controller=null, state=null, pending=null, scanning=false, homes=[], worker=null, detecting=false;
let frame=null, frameAt=0, stateAt=0, frameId=null, boxes=[], boxAt=0, session=0, online=false;
const active=()=>controller?.running && controller.screen_follow && controller.process_mode==='follow';
const streaming=()=>online && (active() || controller?.preview_running);
const nativeFace=()=>active() && state?.hand_mode==='face';
const limit=()=>active()?controller.face_trigger_deg:Number($('trigger').value);
const good=q=>Array.isArray(q) && q.length===6 && q.every(Number.isFinite);
const fresh=()=>online && state?.online && Number(state.age_s)>=0 && Number(state.age_s)+(performance.now()-stateAt)/1000<.25;
const actual=()=>fresh() && actualFeedbackAt(state,stateAt)!==null;
const setText=(node,text)=>{if(node.textContent!==text)node.textContent=text;};
const label=(id,text)=>setText($(id),text);
const message=text=>label('message',text);
let upright=0;
const insights=bindInsights({api,canvas,select:(id,session)=>{
  if(session!==controller?.started_at || !actual() || !active())throw Error('请等待当前会话的有效反馈');
  stopJog();message('');
  return api('robot/screen-face',{face_id:id,started_at:session,stamp:Date.now()+1});
}});
const hasFrame=()=>streaming() && !!frame && performance.now()-frameAt<700;
const isPreview=()=>!controller?.running && !!controller?.preview_running;
const desktop=matchMedia('(min-width:811px)');
let expanded=false;
function focusCamera(on){
  if(expanded===on)return;
  expanded=on;
  const model=document.querySelector('.simulation'), camera=document.querySelector('.camera-card');
  document.querySelector('.left-stack').prepend(on?camera:model);
  document.querySelector('.right-stack').prepend(on?model:camera);
  const swap=$('swap');
  swap.setAttribute('aria-pressed',String(on));
  swap.title=on?'恢复模型主视图':'放大相机画面';
  swap.setAttribute('aria-label',swap.title);
  swap.firstElementChild.hidden=on;swap.lastElementChild.hidden=!on;
}
$('swap').onclick=()=>{
  const focused=$('swap').matches(':focus-visible');
  focusCamera(!expanded);
  if(focused)$('swap').focus({preventScroll:true});
};
desktop.addEventListener('change',()=>{if(!desktop.matches)focusCamera(false);});

async function api(path,body){
  const r=await fetch('/api/'+path,body===undefined?{cache:'no-store',signal:AbortSignal.timeout(9000)}:
    {method:'POST',signal:AbortSignal.timeout(16000),headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'请求失败');
  return data;
}
function clearFrame(){
  session++;frame?.close();frame=frameId=null;boxes=[];frameAt=0;
  upright=0;insights.frame(null);
  worker?.terminate();worker=null;detecting=false;
}
function drawView(){
  const now=performance.now(), angle=limit();
  label('outer',angle+'°');label('inner',angle/4+'°');
  label('degrees',$('trigger').value+'°');
  const valid=hasFrame();
  if(valid || $('empty').hidden)ctx.clearRect(0,0,canvas.width,canvas.height);
  $('empty').hidden=!!valid;
  if(!valid){
    label('emptyLabel',!controller?'正在连接服务…':!online?'服务连接中断':streaming()?'等待相机画面…':
      controller.running?'相机由控制台管理':scanning?'正在查找相机…':
      !$('device').value?'未找到 D435i，请检查连接':'仅预览画面，不使能机械臂');
    return;
  }
  // The server supplies RGB | depth below a header. Mirror the RGB pane once.
  const w=frame.width/2, h=w*.75;
  const side=upright%2;
  if(canvas.width!==(side?480:640)){
    canvas.width=side?480:640;canvas.height=side?640:480;
  }
  ctx.save();ctx.translate(canvas.width/2,canvas.height/2);ctx.scale(-1,1);
  ctx.rotate(-upright*Math.PI/2);
  ctx.drawImage(frame,0,frame.height-h,w,h,-320,-240,640,480);
  ctx.restore();
  // A live controller already outlines faces on its copy of this frame.
  if(!nativeFace() && now-boxAt<230){
    ctx.lineWidth=2;ctx.strokeStyle='#c8d1d6';
    for(const box of boxes){
      ctx.strokeRect(640-box.originX-box.width,box.originY,box.width,box.height);
    }
  }
}
// Standalone preview and already-running older controllers have no marker in
// the JPEG. This worker is display-only. It has no path to the motion API.
async function detectPreview(bitmap){
  if(!worker){
    const w=worker=new Worker('face-worker.js',{type:'module'});
    detecting=true;
    w.onmessage=({data})=>{
      if(w!==worker)return;
      detecting=false;
      if(data.type==='frame'){boxes=data.boxes??(data.box?[data.box]:[]);boxAt=data.time;}
      if(data.type==='error'){boxes=[];message('预览人脸模型加载失败，请运行 python tools/install_models.py --only browser');}
    };
    w.onerror=()=>{if(worker===w)message('预览人脸模型不可用');};
    w.postMessage({type:'init'});return;
  }
  if(detecting)return;
  const w=worker,time=performance.now();detecting=true;
  try{
    const copy=await createImageBitmap(bitmap,0,bitmap.height-480,640,480);
    if(worker!==w){copy.close();return;}
    w.postMessage({bitmap:copy,time},[copy]);
  }catch{if(w===worker)detecting=false;}
}
async function images(){
  const id=session;
  try{
    if(!streaming() || document.hidden)return;
    const res=await fetch('/api/camera.jpg',{cache:'no-store',signal:AbortSignal.timeout(1200)});
    if(res.status!==200 || id!==session)return;
    const key=res.headers.get('X-Frame-Id');
    if(key && key===frameId)return;
    const metadata=res.headers.get('X-Face-Boxes');
    const detected=metadata?JSON.parse(metadata):null;
    const next=await createImageBitmap(await res.blob());
    if(id!==session || !streaming()){next.close();return;}
    frame?.close();frame=next;frameId=key;frameAt=performance.now();
    upright=nativeFace() && detected?detected.turns:0;
    insights.frame(detected?{...detected,at:frameAt}:null);
    if(!nativeFace())detectPreview(next);
    else if(worker){worker.terminate();worker=null;boxes=[];detecting=false;}
  }catch{/* Stale frames are hidden by drawView. */}
  finally{setTimeout(images,streaming() && !document.hidden?85:350);}
}
// A reference pose is useful before initialization. In a live session an
// expired sample must never be replaced with an apparent zero position.
let lastPose=null, rendered=null;
function showPose(home,measured,current){
  const running=controller?.running;
  const command=current && state.source==='command';
  const sample=(measured || command) && good(state.model_joints) && good(state.joints);
  if(!active())lastPose=null;
  if(sample)lastPose=state.model_joints;
  const preview=!running && good(home?.model_joints);
  const roll=controller?.screen_payload?.mount_roll_deg;
  const example=online && !running && !preview && !good(controller?.zero_model_joints) && Number.isFinite(roll);
  const pose=active()?lastPose:running?null:preview?home.model_joints:
    example?assemblyExample(roll):controller?.zero_model_joints;
  const values=sample?state.joints:preview?home.degrees?.map(v=>v*rad):null;
  const visible=good(pose) && Number.isFinite(roll);
  const frozen=active() && !sample && visible;
  label('source',!visible?'等待有效姿态':frozen?'反馈过期 · 已冻结':sample?
    (measured?'真机 · 实测':'真机 · 指令'):preview?'起点预览':example?'装配示意':'电机零位示意');
  label('modelNote',frozen?'上次姿态 · 非实时':sample?(measured?'六轴实测姿态':'指令姿态 · 非实测'):
    preview?home.name:example?'缺少本机零点配置':'无实时姿态');
  $('source').dataset.tone=frozen?'warning':!visible?'':measured?'good':'notice';
  $('scene').style.visibility=visible?'visible':'hidden';
  document.querySelector('.view-tools').hidden=!visible;
  $('modelEmpty').hidden=visible;
  arm.setGeometry(controller?.screen_geometry);
  if(visible && arm.ready() && (rendered?.roll!==roll || pose.some((v,i)=>v!==rendered.pose[i]))){
    arm.showPose(pose,roll);
    rendered={pose,roll};
  }
  joints.forEach((cell,i)=>setText(cell,good(values)?(values[i]/rad).toFixed(1)+'°':'—'));
}

const progress={
  refresh:'正在刷新',preview:'正在打开相机',closePreview:'正在关闭预览',start:'正在初始化',
  follow:'正在开启跟随',pause:'正在暂停',stop:'正在请求回零'
};
function showAction(id,text){
  const waiting=id==='refresh'?scanning:pending?.id===id;
  if($(id).getAttribute('aria-busy')!==String(waiting))$(id).setAttribute('aria-busy',String(waiting));
  label(id+'Label',waiting?progress[id]:text);
}
function update(){
  const running=!!controller?.running, available=online && !pending && !scanning;
  const ready=active() && controller.ready && !controller.stopping;
  const current=active() && fresh(), measured=current && actual();
  const phase=current && state.phase, following=current && state.following;
  const returning=controller?.stopping || phase==='return';
  const home=homes.find(h=>h.id===$('home').value);
  const geometry=controller?.screen_geometry;
  const device=$('device').value;
  const preview=isPreview();
  const saving=controller?.home_save?.state==='returning';
  const canStart=available && !running && device && home?.revision && !saving && !!geometry;
  if(!active() && !preview && !pending)focusCamera(false);
  $('setup').hidden=running;$('controls').hidden=!active();
  $('manage').hidden=!running || !!active();
  $('swap').hidden=!(active() || preview);
  $('rescan').hidden=running || preview || !!device || scanning || !online;
  $('rescan').disabled=!available;
  $('preview').hidden=running || preview || !device || scanning || !online;
  $('preview').disabled=!available || running || !device || preview;
  $('closePreview').hidden=!preview;$('cameraInfo').hidden=preview;
  $('closePreview').disabled=!online || !!pending || !preview;
  $('refresh').disabled=!available || running || preview;
  showAction('refresh','刷新设备');
  $('device').disabled=!available || running || preview;
  $('home').disabled=$('trigger').disabled=$('jogSpeed').disabled=!available || running;
  $('aimCenter').disabled=!available || running || !geometry;
  label('aimReference',geometry?
    (geometry.measured?'实测配置':'示意尺寸，启用前核对')+' · 相机中心高出屏幕中心 '+
    (geometry.camera_body_center_mm[1]-geometry.panel_center_mm[1]).toFixed(0)+' mm':
    controller?.screen_geometry_error||'等待安装参数');
  $('confirm').disabled=!canStart;
  label('jogSpeedValue',$('jogSpeed').value+' cm/s');
  $('start').disabled=!canStart || !$('confirm').checked;
  $('follow').disabled=!available || !ready || !measured || !hasFrame() || following || state.servo_failed || !!phase;
  // Pause and shutdown stay available during a slow follow request.
  $('pause').disabled=!online || !ready || returning || ['pause','stop'].includes(pending?.id);
  $('stop').disabled=!online || !active() || returning || pending?.id==='stop';
  $('pause').classList.toggle('primary',!!following);
  $('follow').classList.toggle('primary',!following);
  showAction('preview','开启预览');
  showAction('closePreview','关闭预览');
  showAction('start','初始化真机');
  showAction('follow',following?'跟随中':'开始跟随');
  showAction('pause','暂停跟随');
  showAction('stop',returning?'正在回零':'退出并回零');
  const mode={following:'平滑转向',braking:'减速中',confirming:'确认偏移',hold:'保持姿态',
    waiting_frame:'画面过期 · 已保持',standby:'待机 · 等待人脸',distance_wait:'确认距离',distance_move:'辅助调距',distance_stop:'调距停止',
    rolling:'J6 旋转中',roll_limit:'J6 旋转受限',roll_done:'J6 旋转完成',
    jog_forward:'W · 手动前进',jog_back:'S · 手动后退',jog_up:'↑ · 手动上升',jog_down:'↓ · 手动下降',
    jog_limit:'运动受限 · 保持',turn_limit:'转向受限 · 保持'};
  const status=!online?'连接中断':running&&!active()?'其他模式占用':!active()?
    (preview?'仅预览':'未使能'):returning?'正在回零':!ready?'初始化中':!current?'等待反馈':
    state.servo_failed?'控制异常':!measured?'等待关节反馈':!following?'已暂停':
    !state.visible && state.motion_mode==='hold'?'等待人脸':mode[state.motion_mode]||'已启用';
  const fault=!online || (current && state.servo_failed);
  const attention=active() && (!measured || !following || !!phase ||
    ['roll_limit','turn_limit','jog_limit','waiting_frame','distance_stop'].includes(state?.motion_mode));
  label('status',status);
  $('status').dataset.tone=fault?'error':attention?'warning':active()?'good':preview?'notice':'';
  label('sessionStatus',!online?'连接中断':returning?'正在回零':fault?'控制异常':!ready?'前往起点':
    !measured?'等待实测反馈':!hasFrame()?'等待画面':following?'跟随已开启':'等待开始');
  $('sessionStatus').dataset.tone=fault?'error':!measured || !hasFrame()?'warning':following?'good':'notice';
  $('note').dataset.error=String(fault || !!(current && state.error));
  $('detectionStats').hidden=!active();
  label('detectionStats',nativeFace()&&current?'人脸 · '+state.depth_status:
    current?(state.visible?'已检出有效人脸':'等待有效人脸'):'等待控制器数据');
  showPose(home,measured,current);
  label('note',!online?'请检查本机服务，连接中断不代表电机停止。':
    running&&!active()?'请使用控制台管理当前任务。':
    measured && !following && state.error?.startsWith('实际关节反馈缺失')?
      '六轴反馈已恢复，跟随仍暂停。确认现场状态后可手动开始跟随。':
    current && state.error?state.error:
    fault?'控制器报告异常，请检查现场和控制台日志。':
    current && ['turn_limit','jog_limit','distance_move','distance_stop','distance_wait'].includes(state.motion_mode) && state.depth_source?state.depth_source:
    returning?'正在回零，请保持运动路径畅通。':
    pending?progress[pending.id]+'，等待控制器确认…':
    active()?(!ready?'正在前往起点，到位后可开始跟随。':!measured?'等待六轴实测反馈，暂不可开始跟随或手动移动。':
      !hasFrame()?'等待相机恢复，仍可暂停或退出并回零。':
      !following?'按空格或点「开始跟随」，启用人脸转向和手动控制。':
      state.motion_mode==='waiting_frame'?'人脸帧已超过 '+state.target_stale_ms+' ms，等待新画面。手动控制仍需有效反馈。':
      state.hand_source==='locked_face'?'仅跟随锁定目标。长时间丢失后请重新点选或恢复自动。':
      state.motion_mode==='standby'?'已保持当前位置。人脸重新出现后，偏移持续超过阈值才会转向。':
      nativeFace() && state.hand_source==='nearest_face'?'优先跟随最近的人脸。前后移动沿起点方向，松开停止平移。':
      nativeFace()?'单脸模式 · 偏角持续超过阈值约 0.25 秒后转向。':'人脸框仅供预览，实际跟随以控制器为准。'):
    scanning?'正在读取相机和已保存的起点…':saving?'正在回零并保存起点。':
    controller?.screen_geometry_error?controller.screen_geometry_error:
    !device?'连接 D435i 后，点「刷新设备」重新识别。':
    !home?(homes.length?'请选择跟随起点。':'还没有起点，请先到控制台示教并保存。'):
    !home.revision?'缺少 HOME 预览版本，请重新启动网页服务并刷新页面。':
    '初始化会使能机械臂并移动至「'+home.name+'」。');
  drawView();
  insights.update({controller,state,active:active(),current,measured,online,home,homes,scanning,
    speed:Number($('jogSpeed').value),hasFrame:hasFrame(),busy:!!pending});
}

let choiceRequest=0;
async function choices(){
  const request=++choiceRequest;
  const priorDevice=$('device').value;
  let selected=$('home').value;
  if(!selected){
    selected=new URLSearchParams(location.search).get('home');
    if(selected===null){
      try{selected=localStorage.getItem('rebot_home_profile');}catch{}
    }
  }
  scanning=true;$('confirm').checked=false;message('');update();
  try{
    const [devices,profiles]=await Promise.allSettled([api('cameras'),api('home')]);
    if(request!==choiceRequest || controller?.running)return;
    const cameras=devices.value?.cameras?.filter(c=>c.model==='d435i')||[];
    $('device').replaceChildren(...cameras.map(c=>new Option('D435i · '+c.serial,c.serial)));
    if(cameras.some(c=>c.serial===priorDevice))$('device').value=priorDevice;
    if(!cameras.length)$('device').add(new Option('未找到 D435i',''));
    showHomeReference(profiles.value?.j6_limits_deg);
    homes=profiles.value?.profiles||[];
    $('home').replaceChildren(new Option('请选择示教起点',''),...homes.map(h=>new Option(h.name,h.id)));
    const saved=controller?.home_save;
    const chosen=selected!=null?homes.find(h=>h.id===selected):
      saved?.state==='saved'?homes.find(h=>h.id===saved.id):homes.find(h=>h.name==='屏幕跟随起点');
    if(chosen)$('home').value=chosen.id;
    if(devices.reason || profiles.reason)message((devices.reason||profiles.reason).message);
    else if(!chosen && selected)message('原起点已不可用，请重新选择。');
  }finally{
    if(request===choiceRequest){scanning=false;update();}
  }
}

// A POST acknowledges receipt only. Wait for a new status sample before
// re-enabling the same action, without blocking a higher priority pause/exit.
function checkPending(requestedAt){
  if(!pending || !(requestedAt>=pending.acceptedAt))return;
  const {id,acceptedAt,session}=pending;
  const confirmed={
    preview:isPreview(),closePreview:!isPreview(),start:active(),
    follow:fresh() && state.following,pause:fresh() && !state.following,
    stop:!controller.running || controller.stopping
  }[id];
  if(confirmed || (session!==controller.started_at && id!=='start'))pending=null;
  else if(performance.now()-acceptedAt>3000){
    message(progress[id]+'超时，请核对控制器状态。');
    pending=null;
  }
}
let lastRun, lastUpdate=0;
async function poll(){
  const requestedAt=performance.now();
  try{
    const [c,s]=await Promise.all([api('controller'),api('state')]);
    const changed=lastRun!==c.running;
    const newSession=changed || c.started_at!==controller?.started_at;
    if(JSON.stringify(controller?.screen_geometry)!==JSON.stringify(c.screen_geometry)){
      $('confirm').checked=false;
      $('aimCenter').checked=false;
    }
    if(newSession || c.preview_running!==controller?.preview_running){
      clearFrame();$('confirm').checked=false;
    }
    if(newSession){
      lastPose=null;
      if(c.running){
        $('aimCenter').checked=!!c.screen_center;
        ++choiceRequest;scanning=false;
        if(Number.isFinite(c.jog_speed_cm_s)){
          $('jogSpeed').value=String(c.jog_speed_cm_s);
          RebotUI.paintRange($('jogSpeed'));
        }
      }
    }
    if(c.preview_failed && !controller?.preview_failed)message('相机预览已退出，请检查连接并刷新设备。');
    controller=c;state=s;stateAt=requestedAt;online=true;lastRun=c.running;
    checkPending(requestedAt);
    showThermalAlert(c.thermal_event);
    showZeroStatus(c);
    if(changed && !c.running)choices();
    if(changed && c.exit_code && !c.running)message(c.error_summary||'控制器已退出，请到控制台查看日志。');
  }catch{online=false;state=null;$('confirm').checked=false;}
  lastUpdate=performance.now();update();
  setTimeout(poll,document.hidden?500:90);
}
async function action(id,path,body={}){
  if($(id).disabled || (pending && id!=='pause' && id!=='stop'))return;
  if(path==='robot/follow' || path==='robot/shutdown'){
    body={...body,started_at:controller?.started_at,stamp:Date.now()};
  }
  stopJog();
  const request=pending={id,session:controller?.started_at};
  $('confirm').checked=false;message('');update();
  try{
    await api(path,body);
    request.acceptedAt=performance.now();
  }catch(e){
    if(pending===request){
      pending=null;
      message(e.name==='TimeoutError'?'请求结果未确认，请检查控制器状态。':e.message);
      update();
    }
  }
}
const stopJog=bindScreenJog(()=>({
  show:true,controller,online,busy:!!pending,fresh:fresh(),frameAt,
  following:state?.following,fault:state?.servo_failed || !!state?.phase || !actual(),
  mode:state?.motion_mode,detail:state?.depth_source,telemetry:state
}), {follow:$('follow'), pause:$('pause')});
for(const id of ['trigger','jogSpeed','device','home','aimCenter'])$(id).oninput=()=>{$('confirm').checked=false;update();};
$('home').onchange=()=>{
  try{localStorage.setItem('rebot_home_profile',$('home').value);}catch{}
  message('');$('confirm').checked=false;update();
};
$('confirm').onchange=update;
$('rescan').onclick=$('refresh').onclick=choices;
$('preview').onclick=()=>action('preview','camera/start',{serial:$('device').value});
$('closePreview').onclick=()=>action('closePreview','camera/stop');
$('start').onclick=()=>action('start','robot/start',{camera:'d435i',serial:$('device').value,gripper:false,
  home_profile:$('home').value,home_revision:homes.find(h=>h.id===$('home').value)?.revision,
  screen_follow:true,face_trigger_deg:limit(),
  jog_speed_cm_s:Number($('jogSpeed').value),screen_center:$('aimCenter').checked,confirm_home:$('confirm').checked});
$('follow').onclick=()=>action('follow','robot/follow',{enabled:true});
$('pause').onclick=()=>action('pause','robot/follow',{enabled:false});
$('stop').onclick=()=>action('stop','robot/shutdown');
// Age the last sample even while a GET is stalled.
setInterval(()=>{if(!document.hidden && performance.now()-lastUpdate>180)update();},120);
function draw(){arm.draw();requestAnimationFrame(draw);}
requestAnimationFrame(draw);poll();images();

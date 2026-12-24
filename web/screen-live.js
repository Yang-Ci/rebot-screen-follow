'use strict';
const $=id=>document.getElementById(id);
const canvas=document.querySelector('#view canvas'), ctx=canvas.getContext('2d');
const arm=createScreenArm($('scene'),.44), rad=Math.PI/180;
const joints=arm.pose.map((_,i)=>{
  const cell=document.createElement('div'), value=document.createElement('b');
  value.textContent='—';cell.append('J'+(i+1),value);$('joints').append(cell);return value;
});
let controller=null, state=null, busy=false, homes=[], worker=null, detecting=false;
let frame=null, frameAt=0, stateAt=0, frameId=null, box=null, boxAt=0, session=0, online=false;
const active=()=>controller?.running && controller.screen_follow && controller.process_mode==='follow';
const streaming=()=>online && (active() || controller?.preview_running);
const nativeFace=()=>active() && state?.hand_mode==='face';
const limit=()=>active()?controller.face_trigger_deg:Number($('trigger').value);
const good=q=>Array.isArray(q) && q.length===6 && q.every(Number.isFinite);
const fresh=()=>state?.online && Number(state.age_s)+(performance.now()-stateAt)/1000<.35;
const message=text=>{$('message').textContent=text;};

async function api(path,body){
  const r=await fetch('/api/'+path,body===undefined?{cache:'no-store',signal:AbortSignal.timeout(9000)}:
    {method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const data=await r.json();
  if(!r.ok)throw Error(data.error||'请求失败');
  return data;
}
function clearFrame(){
  session++;frame?.close();frame=box=frameId=null;frameAt=0;
  worker?.terminate();worker=null;detecting=false;
}
function drawView(){
  const now=performance.now(), angle=limit();
  $('outer').textContent=angle+'°';$('inner').textContent=angle/4+'°';
  $('degrees').textContent=$('trigger').value+'°';
  ctx.clearRect(0,0,640,480);
  const valid=streaming() && frame && now-frameAt<700;
  $('empty').hidden=!!valid;
  if(!valid){
    $('empty').textContent=streaming()?'等待新画面':'等待相机画面';
    return;
  }
  // The server supplies RGB | depth below a header. Mirror the RGB pane once.
  const w=frame.width/2, h=w*.75;
  ctx.save();ctx.translate(640,0);ctx.scale(-1,1);
  ctx.drawImage(frame,0,frame.height-h,w,h,0,0,640,480);
  ctx.restore();
  // Calibrated RGB intrinsics of the connected D435i at 640 x 480.
  const cx=640-319.673,cy=245.812;
  function dot(x,y,r,fill){
    ctx.beginPath();ctx.arc(x,y,r,0,Math.PI*2);ctx.fillStyle=fill;ctx.fill();
  }
  ctx.lineWidth=2;
  for(const [deg,color,dashes] of [[angle,'#c3e963',[7,6]],[angle/4,'#75e1ce',[]]]){
    const k=Math.tan(deg*rad);
    ctx.setLineDash(dashes);ctx.strokeStyle=color;ctx.beginPath();
    ctx.ellipse(cx,cy,k*605.355,k*603.805,0,0,2*Math.PI);ctx.stroke();
  }
  if(!nativeFace() && box && now-boxAt<230){
    const x=640-box.originX-box.width/2,y=box.originY+box.height/2;
    ctx.strokeStyle='#75baff';ctx.strokeRect(x-box.width/2,y-box.height/2,box.width,box.height);
    dot(x,y,12,'#192f46');dot(x,y,10,'#57b4ff');dot(x-3,y-3,3,'#e2f4ff');
  }
  dot(cx,cy,6,'#17262b');dot(cx,cy,4,'#fff');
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
      if(data.type==='frame'){box=data.box;boxAt=data.time;}
      if(data.type==='error'){box=null;message('预览人脸模型加载失败');}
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
    const next=await createImageBitmap(await res.blob());
    if(id!==session || !streaming()){next.close();return;}
    frame?.close();frame=next;frameId=key;frameAt=performance.now();
    if(!nativeFace())detectPreview(next);
    else if(worker){worker.terminate();worker=null;box=null;detecting=false;}
  }catch{/* Stale frames are hidden by drawView. */}
  finally{setTimeout(images,streaming() && !document.hidden?85:350);}
}
function update(){
  const running=!!controller?.running, available=online && !busy;
  const ready=active() && controller.ready && !controller.stopping;
  const current=active() && fresh();
  $('setup').hidden=running;$('controls').hidden=!active();
  $('preview').textContent=controller?.preview_running?'关闭预览':'仅预览';
  $('preview').disabled=!available || running || (!$('device').value && !controller?.preview_running);
  $('device').disabled=!available || running || controller?.preview_running;
  $('home').disabled=$('trigger').disabled=$('confirm').disabled=!available || running;
  $('start').disabled=!available || running || !homes.length || !$('device').value ||
    !$('home').value || !$('confirm').checked || controller?.home_save?.state==='returning';
  const measured=current && state.source==='actual';
  $('follow').disabled=!available || !ready || !measured || !frame || performance.now()-frameAt>700 || state.following || state.servo_failed || state.phase==='home';
  $('pause').disabled=!available || !ready;
  $('stop').disabled=!available || !active() || controller.stopping;
  const phase=state?.phase, following=current && state.following;
  const mode={following:'平滑转向',braking:'减速中',confirming:'确认偏移',hold:'圈内保持',
    rolling:'J6 旋转中',roll_limit:'J6 旋转受限',roll_done:'J6 旋转完成',
    jog_forward:'W · 手动前进',jog_back:'S · 手动后退',jog_limit:'运动受限 · 保持'};
  $('status').textContent=!online?'连接中断':running&&!active()?'其他模式占用':!active()?
    (controller?.preview_running?'仅预览':'未使能'):controller.stopping||phase==='return'?'正在回零':
    !ready?'初始化中':!current?'等待反馈':state.servo_failed?'控制异常':!measured?'等待关节反馈':!following?'已暂停':
    !state.visible && state.motion_mode==='hold'?'等待人脸':mode[state.motion_mode]||'已启用';
  const home=homes.find(h=>h.id===$('home').value);
  const q=current?state.model_joints:!running?home?.model_joints:null;
  const values=current?state.joints:!running?home?.degrees?.map(v=>v*rad):null;
  $('source').textContent=current?(state.source==='actual'?'真机 · 实测':'真机 · 指令'):!running&&home?'起点预览':'等待数据';
  $('modelNote').textContent=current?(state.source==='actual'?'六轴实测姿态':'指令姿态 · 非实测'):!running&&home?home.name:'无实时姿态';
  const pose=good(q)?q:controller?.zero_model_joints;
  const roll=controller?.screen_payload?.mount_roll_deg;
  const canDraw=good(pose) && Number.isFinite(roll);
  $('scene').style.visibility=canDraw?'visible':'hidden';
  if(canDraw && arm.ready())arm.showPose(pose,roll);
  if(!good(q)){
    $('source').textContent=canDraw?'电机零位示意':'等待有效姿态';
    $('modelNote').textContent='无实时姿态';
  }
  joints.forEach((cell,i)=>{cell.textContent=good(values)?(values[i]/rad).toFixed(1)+'°':'—';});
  $('detectionStats').textContent=nativeFace()&&current?'人脸 · '+state.depth_status:
    active()?(current?(state.visible?'控制器已检出有效人脸':'控制器等待有效人脸'):'等待控制器数据'):
    controller?.preview_running?'蓝球仅供预览，未连接电机':'选择已示教的起点，初始化后再开始跟随。';
  $('note').textContent=!online?'请检查本机服务，连接中断不代表电机停止。':
    running&&!active()?'请使用控制台管理当前任务。':
    measured && !following && state.error?.startsWith('实际关节反馈缺失')?
      '六轴反馈已恢复，跟随仍暂停。确认现场状态后可手动开始跟随。':
    current && state.error?state.error:
    active()?(nativeFace()?(state.hand_source==='nearest_face'?
      '按住 W 沿所选 HOME 正前方移动，S 反向后退。屏幕可同时跟脸转向。松键停止前后移动。':
      '当前为单脸模式。蓝球越过虚线圈约 0.25 秒后转向。橙色表示深度无效。'):
      '本次使用 '+limit()+'°。蓝球为浏览器预览，实际跟随以控制器检测结果为准。'):
    '初始化会移动到所选起点。W / S 沿起点的屏幕正前方往返，人脸只控制转向。';
  drawView();
}
async function choices(){
  try{
    const [cameras,profiles]=await Promise.all([api('cameras'),api('home')]);
    showHomeReference(profiles.j6_limits_deg);
    homes=profiles.profiles;
    $('device').replaceChildren(...cameras.cameras.filter(c=>c.model==='d435i').map(c=>new Option('D435i · '+c.serial,c.serial)));
    if(!$('device').value)$('device').add(new Option('未找到 D435i，连接后刷新',''));
    $('home').replaceChildren(new Option('请选择示教起点',''),...homes.map(h=>new Option(h.name,h.id)));
    const saved=controller?.home_save;
    const requested=new URLSearchParams(location.search).get('home');
    const chosen=requested!==null?homes.find(h=>h.id===requested):
      saved?.state==='saved'?homes.find(h=>h.id===saved.id):homes.find(h=>h.name==='屏幕跟随起点');
    if(chosen)$('home').value=chosen.id;
    else if(requested!==null)message('链接中的起点不存在，请手动选择。');
  }catch(e){message(e.message);}
  $('confirm').checked=false;update();
}
let lastRun;
async function poll(){
  try{
    const [c,s]=await Promise.all([api('controller'),api('state')]);
    const changed=lastRun!==c.running;
    if(changed || c.started_at!==controller?.started_at || c.preview_running!==controller?.preview_running){
      clearFrame();$('confirm').checked=false;
    }
    controller=c;state=s;stateAt=performance.now();online=true;lastRun=c.running;
    showThermalAlert(c.thermal_event);
    showZeroStatus(c);
    if(changed && !c.running)choices();
    if(c.exit_code && !c.running)message(c.error_summary||'控制器已退出，请到控制台查看日志。');
  }catch{online=false;state=null;$('confirm').checked=false;}
  update();setTimeout(poll,document.hidden?500:90);
}
async function action(path,body={}){
  if(busy)return;
  stopJog();busy=true;message('');update();
  try{await api(path,body);$('confirm').checked=false;}
  catch(e){message(e.message);}
  finally{busy=false;update();}
}
const stopJog=bindScreenJog(()=>({
  show:true,controller,online,busy,fresh:fresh(),frameAt,
  following:state?.following,fault:state?.servo_failed || !!state?.phase || state?.source!=='actual',
  mode:state?.motion_mode,detail:state?.depth_source
}), {follow:$('follow'), pause:$('pause')});
for(const id of ['trigger','device','home'])$(id).oninput=()=>{$('confirm').checked=false;update();};
$('confirm').onchange=update;
$('preview').onclick=()=>action(controller.preview_running?'camera/stop':'camera/start',{serial:$('device').value});
$('start').onclick=()=>action('robot/start',{camera:'d435i',serial:$('device').value,gripper:false,
  home_profile:$('home').value,screen_follow:true,face_trigger_deg:limit(),confirm_home:$('confirm').checked});
$('follow').onclick=()=>action('robot/follow',{enabled:true});
$('pause').onclick=()=>action('robot/follow',{enabled:false});
$('stop').onclick=()=>action('robot/shutdown');
function draw(){arm.draw();requestAnimationFrame(draw);}
requestAnimationFrame(draw);poll();images();

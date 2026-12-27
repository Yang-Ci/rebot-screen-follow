'use strict';
const $=id=>document.getElementById(id);
const canvas=document.querySelector('canvas'), ctx=canvas.getContext('2d'), video=document.querySelector('video');
const arm=createScreenArm($('scene')), V=THREE.Vector3, rad=Math.PI/180;
const initialNote=$('note').textContent;
const labels=arm.pose.map((_,i)=>{
  const cell=document.createElement('div'), value=document.createElement('b');
  cell.append('J'+(i+1),value);$('joints').append(cell);return value;
});
let source='manual', target={x:.57,y:.45}, tracking=false, pending=null, previous=performance.now();
let face=null, bystanders=[], count=0, filtered=null, demoStart=null, lastOutside=0, lastGateFrame=-1;
let stream=null, worker=null, epoch=0, busy=false, lastResult=0, lastVideo=-1;
const velocity=new V();
let timing=new FaceTiming();
let lastFaceTime=null;
let lastReadout=0;
// Report detector throughput, separately from camera capture and 3D rendering.
let sampleStart=0, samples=0, singles=0, widthSum=0, delaySum=0;
function reportDetection(time,box,delay) {
  if(!sampleStart)sampleStart=time;
  samples++;delaySum+=delay;
  if(box){singles++;widthSum+=box.width;}
  const elapsed=time-sampleStart;
  if(elapsed<1000)return;
  const width=singles?Math.round(widthSum/singles)+' px':'—';
  $('detectionStats').textContent='单脸检出率 '+Math.round(100*singles/samples)+'%　检测 '+
    Math.round(1000*samples/elapsed)+' 帧/秒　平均脸宽 '+width+
    '　平均延迟 '+Math.round(delaySum/samples)+' ms';
  sampleStart=time;samples=singles=widthSum=delaySum=0;
}
function forgetTrack() {
  tracking=false;pending=null;filtered=null;lastGateFrame=-1;lastOutside=0;
}
function hold() {
  forgetTrack();velocity.set(0,0,0);
}
function expireFace() {
  // Drop the old goal, but keep velocity for the normal deceleration ramp.
  lastFaceTime=null;target=face=null;forgetTrack();
}
function manual(note=initialNote) {
  epoch++;worker?.terminate();worker=null;
  stream?.getTracks().forEach(t=>t.stop());stream=null;video.srcObject=null;video.hidden=true;
  $('simLegend').hidden=false;
  busy=false;face=null;bystanders=[];count=0;lastVideo=-1;lastResult=0;lastFaceTime=null;
  timing=new FaceTiming();
  sampleStart=samples=singles=widthSum=delaySum=0;
  $('detectionStats').hidden=true;
  source='manual';demoStart=null;hold();target={x:.5,y:.5};
  $('view').style.aspectRatio='4/3';$('title').textContent='拖动目标测试';
  $('start').textContent='开启电脑摄像头';$('demo').textContent='演示移动';$('note').textContent=note;
}
function cameraMode(){return source==='camera'||source==='loading';}
async function startCamera() {
  manual();const id=epoch;source='loading';target=null;
  $('simLegend').hidden=true;
  $('title').textContent='电脑摄像头';$('start').textContent='取消启动';
  $('note').textContent='请允许访问摄像头，正在加载本地人脸模型…';
  try {
    const capture=await navigator.mediaDevices.getUserMedia({video:{facingMode:'user',width:{ideal:640},height:{ideal:480}},audio:false});
    if(id!==epoch){capture.getTracks().forEach(t=>t.stop());return;}
    stream=capture;video.srcObject=capture;video.hidden=false;
    stream.getVideoTracks()[0].onended=()=>{if(id===epoch)manual('摄像头已断开，已返回模拟。');};
    await video.play();
    if(id!==epoch)return;
    $('view').style.aspectRatio=video.videoWidth+'/'+video.videoHeight;
    worker=new Worker('face-worker.js',{type:'module'});
    worker.onerror=()=>{if(id===epoch)manual('识别程序加载失败，请检查本地服务。');};
    worker.onmessage=({data})=>{
      if(id!==epoch)return;
      if(data.type==='error'){manual('请检查浏览器模型，运行 python tools/install_models.py --only browser。'+data.message);return;}
      if(data.type==='ready'){
        timing.replyAt=performance.now();
        source='camera';$('start').textContent='关闭摄像头';
        $('detectionStats').hidden=false;
        $('detectionStats').textContent='正在统计单脸检出率…';
        $('note').textContent='向一侧移动并保持片刻，屏幕就会转向。多人入镜时显示所有人脸框，模拟器暂停转向。';return;
      }
      busy=false;
      if(data.time<=lastResult)return;
      lastResult=data.time;count=data.count;
      const b=data.box,w=video.videoWidth,h=video.videoHeight;
      const received=performance.now();
      reportDetection(received,b,received-data.time);
      if(lastFaceTime!==null && timing.expired(received))expireFace();
      const accepted=timing.update(data.time,received,!!b && count===1);
      bystanders=count>1 && !timing.delayed ? data.boxes??[] : [];
      if(count>1){
        expireFace();hold();return;
      }
      if(!accepted){
        if(timing.expired(received))expireFace();
        return;
      }
      lastFaceTime=data.time;
      target={x:1-(b.originX+b.width/2)/w,y:(b.originY+b.height/2)/h,w:b.width/w,h:b.height/h};
      if(!face)face={...target};
    };
    worker.postMessage({type:'init'});
  } catch(e) {
    if(id===epoch)manual(e.name==='NotAllowedError'?'未获得摄像头权限，请允许后重试。':'无法使用摄像头：'+e.message);
  }
}
async function capture(){
  if(busy||video.readyState<2||lastVideo===video.currentTime)return;
  const id=epoch;busy=true;lastVideo=video.currentTime;
  try {
    const now=performance.now();
    const bitmap=await createImageBitmap(video);
    if(id!==epoch){bitmap.close();return;}
    worker.postMessage({bitmap,time:now},[bitmap]);
  }catch(e){if(id===epoch)manual('读取画面失败：'+e.message);}
}
$('start').onclick=()=>cameraMode()?manual():startCamera();
$('demo').onclick=()=>{
  if(source==='demo'){manual();return;}
  manual();arm.reset();source='demo';demoStart=performance.now();
  $('title').textContent='模拟目标移动';$('demo').textContent='停止演示';
  $('note').textContent='先小幅移动，再移向两侧，最后回到中心。蓝点是模拟目标，白点是屏幕朝向。';
};
$('reset').onclick=()=>{if(!cameraMode())manual();hold();arm.reset();};
$('trigger').oninput=()=>{
  const angle=+$('trigger').value;hold();
  $('outer').textContent=document.querySelector('output').value=angle+'°';
  $('inner').textContent=angle/4+'°';
};
function suspend(){if(cameraMode())manual('已释放摄像头，点击按钮可重新开启。');}
document.addEventListener('visibilitychange',()=>{if(document.hidden)suspend();});
window.addEventListener('pagehide',suspend);
function drag(e){
  if(cameraMode())return;
  if(source==='demo')manual();
  const rect=canvas.getBoundingClientRect();
  target={x:THREE.MathUtils.clamp((e.clientX-rect.left)/rect.width,.02,.98),
          y:THREE.MathUtils.clamp((e.clientY-rect.top)/rect.height,.02,.98)};
}
canvas.onpointerdown=e=>{canvas.setPointerCapture(e.pointerId);drag(e);};
canvas.onpointermove=e=>{if(canvas.hasPointerCapture(e.pointerId))drag(e);};
canvas.onkeydown=e=>{
  if(cameraMode())return;
  const delta={ArrowUp:[0,-1],ArrowDown:[0,1],ArrowLeft:[-1,0],ArrowRight:[1,0]}[e.key];
  if(e.key==='Home'){manual();return;}
  if(!delta)return;
  e.preventDefault();if(source==='demo')manual();
  for(const [i,k] of ['x','y'].entries())target[k]=THREE.MathUtils.clamp(target[k]+delta[i]*.05,.02,.98);
};
function circle(x,y,r,color,fill=false){
  ctx.beginPath();ctx.arc(x,y,r,0,2*Math.PI);ctx.strokeStyle=ctx.fillStyle=color;
  if(fill)ctx.fill();else ctx.stroke();
}
function paint(w,h,f,n,limit){
  ctx.clearRect(0,0,w,h);ctx.lineWidth=1.5;
  if(cameraMode()){
    if(face){
      ctx.strokeStyle='#75baff';
      ctx.strokeRect((face.x-face.w/2)*w,(face.y-face.h/2)*h,face.w*w,face.h*h);
    }else if(bystanders.length && performance.now()-lastResult<=FaceTiming.MAX_DELAY_MS){
      const sx=w/video.videoWidth, sy=h/video.videoHeight;
      ctx.strokeStyle='#c8d1d6';
      for(const b of bystanders){
        ctx.strokeRect(w-(b.originX+b.width)*sx,b.originY*sy,b.width*sx,b.height*sy);
      }
    }
    return;
  }
  // The manual simulator uses a draggable target and heading guides.
  const cx=w/2-n.y*f/n.z,cy=h/2-n.x*f/n.z;
  ctx.fillStyle='#36435b';
  for(let x=w/2%20;x<w;x+=20)for(let y=h/2%20;y<h;y+=20)ctx.fillRect(x,y,1.5,1.5);
  ctx.setLineDash([5,4]);circle(cx,cy,Math.tan(limit)*f,'#68acff');
  ctx.setLineDash([]);circle(cx,cy,Math.tan(limit/4)*f,'#48d5c1');
  if(target){
    const x=target.x*w,y=target.y*h;
    circle(x,y,17,'#68aeff38',true);circle(x,y,12,'#7abfff');
    circle(x,y,7,'#68aeff',true);
  }
  circle(cx,cy,4,'white',true);
}
function tick(now){
  const dt=Math.min(.06,(now-previous)/1000);previous=now;
  const w=canvas.clientWidth,h=canvas.clientHeight,f=w/(2*Math.tan(30*rad)),limit=+$('trigger').value*rad;
  if(canvas.width!==w*2||canvas.height!==h*2){canvas.width=w*2;canvas.height=h*2;ctx.scale(2,2);}
  if(source==='demo'){
    const t=(now-demoStart)/1000;
    target=t<1.6?{x:.5+.08*Math.sin(t*4),y:.5}:t<5?{x:.84,y:.42}:t<10?{x:.2,y:.59}:{x:.5,y:.5};
    if(t>14)manual('演示完成。可拖动蓝点或开启电脑摄像头继续测试。');
  } else if(source==='camera'){
    capture();
    if(lastFaceTime!==null && timing.expired(performance.now()))expireFace();
    // Animate the overlay at display cadence. Never feed interpolated
    // coordinates back into the controller or count them as detections.
    if(face && target){
      const alpha=1-Math.exp(-dt/.125);
      for(const key of ['x','y','w','h'])face[key]+=(target[key]-face[key])*alpha;
    }
  }
  const n=arm.normal(),goal=new V();
  let error=0;
  const gap=source==='camera' && target && lastResult!==lastFaceTime;
  if(!arm.ready())hold();
  else if(gap){
    // Keep an existing turn continuous. No extrapolation, acceleration or
    // confirmation on frames with no detected face.
    if(tracking)goal.copy(velocity);
    if(filtered)error=n.angleTo(filtered);
  }else if(target){
    // Facing the display at HOME, link6 +X points up and +Y points left.
    const ray=new V((.5-target.y)*h/f,(.5-target.x)*w/f,1).normalize();
    if(!filtered)filtered=ray.clone();
    filtered.lerp(ray,1-Math.exp(-dt/.09)).normalize();
    error=n.angleTo(filtered);
    if(tracking && error<=limit/4)tracking=false;
    // Count distinct detections, not redraws of a single webcam frame.
    const stamp=source==='camera'?lastFaceTime:now;
    if(!tracking && stamp!==lastGateFrame){
      lastGateFrame=stamp;
      if(error>=limit && n.angleTo(ray)>=limit-1.5*rad){
        lastOutside=stamp;
        pending??=stamp;
        if(stamp-pending>=250){tracking=true;pending=null;}
      }else if(error<limit-1.5*rad || stamp-lastOutside>120)pending=null;
    }
    if(tracking)goal.crossVectors(n,filtered).setLength(Math.min(12*rad,error*1.5));
  }
  velocity.add(goal.sub(velocity).clampLength(0,35*rad*dt));
  arm.move(velocity,dt);
  const moving=velocity.length()>1e-6;
  // Updating all numeric labels every frame forces unnecessary layout.
  if(now-lastReadout>=80){
    lastReadout=now;
    let status;
    if(source==='loading')status='正在启动';
    else if(!target && moving)status='减速中';
    else if(!target && now-timing.replyAt>600)status='检测超时';
    else if(!target && timing.delayed)status='检测延迟高';
    else if(!target)status=count>1?'多人 · 保持':'等待人脸';
    else status=tracking?'平滑转向':moving?'减速中':pending!==null?'确认偏移':'屏幕稳定';
    $('status').textContent=status;
    $('time').textContent=Math.round(pending===null?0:Math.min(250,lastGateFrame-pending))+' ms';
    $('error').textContent=target?(error/rad).toFixed(1)+'°':'—';
    $('speed').textContent=(velocity.length()/rad).toFixed(1)+'°/s';
    labels.forEach((label,i)=>label.textContent=(arm.pose[i]/rad).toFixed(1)+'°');
  }
  paint(w,h,f,moving?arm.normal():n,limit);arm.draw();requestAnimationFrame(tick);
}
requestAnimationFrame(tick);

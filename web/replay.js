'use strict';
// This player reads a static kinematic trace. It has no controller endpoints.
const byId=id=>document.getElementById(id);
const arm=createScreenArm(byId('scene'),-.385,{distance:1.12,light:.68});
const ctx=byId('meter').getContext('2d');
function palette(){
  const css=getComputedStyle(byId('meter'));
  return ['trace','guide','graphite','muted','ink'].map(k=>css.getPropertyValue('--'+k).trim());
}
let colors=palette();
const rad=Math.PI/180;
const compact=matchMedia('(max-width:565px)');
const degrees=a=>(Math.abs(a)<.05*rad?0:a/rad).toFixed(1)+'°';
const names={moving:'平滑转向',confirm:'确认偏移',hold:'保持位置',rolling:'J6 旋转中',
  roll_done:'旋转到位',jog_forward:'W · 前进',jog_back:'S · 后退',jog_up:'↑ · 上升',jog_down:'↓ · 下降'};
const cells=arm.pose.map((_,i)=>{
  const cell=document.createElement('span'),label=document.createElement('b'),q=document.createElement('span');
  label.textContent='J'+(i+1);
  cell.append(label,q);byId('angles').append(cell);return q;
});
const clock=s=>[s/60,s%60].map(n=>String(Math.floor(n)).padStart(2,'0')).join(':');
function circle(x,y,r,color,fill=false,start=0,end=2*Math.PI){
  ctx.beginPath();ctx.arc(x,y,r,start,end);ctx.strokeStyle=ctx.fillStyle=color;
  if(fill)ctx.fill();else ctx.stroke();
}
function label(text,x,y,color){
  ctx.fillStyle=color;ctx.textAlign='center';
  ctx.font=compact.matches?'600 43px system-ui':'600 28px system-ui';
  ctx.fillText(text,x,y,Math.min(x,600-x)*2-10);
}
function meter(stage,q){
  const [blue,guide,grey,muted,ink]=colors;
  ctx.clearRect(0,0,600,340);ctx.lineWidth=3;
  for(let x=0;x<600;x+=30)for(let y=20;y<340;y+=30)circle(x,y,1.8,grey,true);
  if(stage<3){
    const x=300-8*q[6],y=170+8*q[7];
    ctx.setLineDash([8,7]);circle(300,170,64,guide);ctx.setLineDash([]);
    circle(300,170,16,ink);
    circle(x,y,29,'#6fbbff40',true);circle(x,y,15,blue,true);
    circle(300,170,6,'#fff',true);
    label('目标偏角',300,303,muted);
    return Math.hypot(q[6],q[7]).toFixed(1)+'°';
  }
  if(stage===3||stage===4){
    ctx.fillStyle=grey;ctx.fillRect(62,155,476,14);
    const advance=Math.max(0,476*q[8]/120);
    ctx.fillStyle=guide;ctx.fillRect(62,155,advance,14);
    circle(62+advance,162,18,blue,true);
    label('HOME',84,230,muted);label('12 cm',516,230,muted);
    return (q[8]/10).toFixed(1)+' cm';
  }
  if(stage===5){
    const lift=Math.max(0,q[8])*3.3;
    ctx.fillStyle=grey;ctx.fillRect(293,45,14,230);
    ctx.fillStyle=guide;ctx.fillRect(293,275-lift,14,lift);
    circle(300,275-lift,18,blue,true);
    label('7 cm',390,58,muted);label('0 cm',390,282,muted);
    return (q[8]/10).toFixed(1)+' cm';
  }
  const angle=q[5];
  ctx.save();ctx.translate(300,173);ctx.rotate(angle);ctx.lineWidth=6;
  ctx.strokeStyle=guide;ctx.strokeRect(-118,-74,236,148);
  ctx.fillStyle=blue;ctx.fillRect(-34,-94,68,12);
  circle(0,0,27,guide);circle(0,0,8,blue,true);ctx.restore();
  return degrees(angle);
}
async function loadReplay(){
  const response=await fetch('screen-replay.json');
  if(!response.ok)throw Error('缺少轨迹');
  const {fps,chapters,samples}=await response.json();
  const duration=(samples.length-1)/fps,params=new URLSearchParams(location.search);
  const buttons=chapters.map(([start,title],i)=>{
    const button=document.createElement('button'),stamp=document.createElement('small');
    stamp.textContent=clock(start);
    button.append(stamp,title);
    button.onclick=()=>jump(i);
    button.disabled=true;
    byId('chapters').append(button);
    return button;
  });
  let cursor=0,last=performance.now(),playing=false,stage=-1;
  function jump(index){
    if(!chapters[index])return;
    seek(chapters[index][0]);play(true);
  }
  function seek(seconds){
    cursor=Math.min(duration,Math.max(0,seconds));
    const index=Math.min(samples.length-2,Math.floor(cursor*fps));
    const a=samples[index],b=samples[index+1],f=cursor*fps-index;
    const q=a.map((v,i)=>i===9?v:v+(b[i]-v)*f);
    const current=chapters.filter(([start])=>cursor>=start).length-1;
    if(current!==stage){
      stage=current;
      buttons.forEach((button,i)=>button.setAttribute('aria-current',i===stage?'step':'false'));
      byId('heading').textContent=chapters[stage][1];
      byId('hint').textContent=chapters[stage][2];
      byId('step').textContent='片段 '+String(stage+1).padStart(2,'0')+' / '+String(chapters.length).padStart(2,'0');
      byId('prev').disabled=stage===0;
      byId('next').disabled=stage===chapters.length-1;
    }
    byId('value').textContent=meter(stage,q);
    byId('state').textContent=names[q[9]];
    byId('clock').textContent=clock(cursor)+' / '+clock(duration);
    byId('seek').value=cursor;
    byId('seek').style.setProperty('--progress',100*cursor/duration+'%');
    cells.forEach((cell,i)=>cell.textContent=degrees(q[i]));
    arm.showPose(q.slice(0,6),0);
    arm.draw();
  }
  function play(value){
    if(value&&cursor>=duration)seek(0);
    playing=value;last=performance.now();
    const toggle=byId('play');
    toggle.dataset.playing=String(playing);
    toggle.title=playing?'暂停':'播放';
    toggle.setAttribute('aria-label',toggle.title);
  }
  function tick(now){
    if(playing&&arm.ready()){
      seek(cursor+Math.max(0,now-last)*Number(byId('rate').value)/1000);
      if(cursor>=duration)play(false);
    }else arm.draw();
    last=now;
    requestAnimationFrame(tick);
  }
  byId('prev').onclick=()=>jump(stage-1);
  byId('next').onclick=()=>jump(stage+1);
  byId('play').onclick=()=>play(!playing);
  window.addEventListener('rebot-log-open',()=>play(false));
  byId('seek').max=duration;
  byId('seek').oninput=e=>seek(Number(e.target.value));
  const start=chapters[Number(params.get('stage'))-1]?.[0]||0;
  function ready(){
    if(!arm.ready()){requestAnimationFrame(ready);return;}
    colors=palette();
    byId('play').disabled=byId('seek').disabled=false;
    buttons.forEach(button=>button.disabled=false);
    seek(start);play(params.get('play')==='1' && byId('logReview').hidden);
    window.addEventListener('rebot-theme',()=>{colors=palette();seek(cursor);});
    compact.addEventListener('change',()=>seek(cursor));
    byId('movie').dataset.ready='1';
    requestAnimationFrame(tick);
  }
  ready();
}
loadReplay().catch(()=>{byId('heading').textContent='加载失败';byId('hint').textContent='请检查本地服务和轨迹文件。';});

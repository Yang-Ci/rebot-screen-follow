'use strict';

// The JPEG is rotated upright, mirrored, and fitted with object-fit:contain.
// Undo the letterbox, mirror and rotation before hit-testing native RGB boxes.
function faceAtPoint(rect, x, y, frame) {
  const turns=frame?.turns??0, side=turns%2;
  if(!Array.isArray(frame?.boxes) || ![0,1,2,3].includes(turns))return null;
  const scale=Math.min(rect.width/(side?480:640),rect.height/(side?640:480));
  if(!(scale>0))return null;
  const dx=(rect.left+rect.width/2-x)/scale,dy=(y-rect.top-rect.height/2)/scale;
  const [rx,ry]=[[dx,dy],[-dy,dx],[-dx,-dy],[dy,-dx]][turns];
  const u=.5+rx/640,v=.5+ry/480;
  if(u<0 || u>1 || v<0 || v>1)return null;
  const hits=frame.boxes.filter(([,cx,cy,w,h])=>Math.abs(cx-u)<=w/2 && Math.abs(cy-v)<=h/2);
  return hits.length===1?hits[0][0]:null;
}

// Rank the boxes as the user sees them, including after a J6 quarter turn.
// The selected value always remains a track ID, never a position in this list.
function faceOrder({boxes,turns=0}){
  return boxes.map(([id,x,y])=>{
    const [u,v]=[[1-x,y],[1-y,1-x],[x,1-y],[y,x]][turns];
    return {id,u,v};
  }).sort((a,b)=>a.u-b.u || a.v-b.v || a.id-b.id).map(row=>row.id);
}

function bindInsights({api,select,canvas}){
  const node=id=>document.getElementById(id);
  const text=(el,value)=>{if(el.textContent!==value)el.textContent=value;};
  const label=(id,value)=>text(node(id),value);
  const fmt=(v,n=0,unit='')=>Number.isFinite(v)?v.toFixed(n)+unit:'—';
  const deg=180/Math.PI;
  const measured=geometry=>geometry?.measured?'实测尺寸':'示意尺寸';
  const make=(parent,kind,content='')=>{
    const el=document.createElement(kind);el.textContent=content;parent.append(el);return el;
  };
  const directions=[['forward','前进'],['back','后退'],['up','上升'],['down','下降']];
  const bars=directions.map(([,title])=>{
    const item=make(node('strokes'),'div');
    make(item,'span',title);
    const value=make(item,'strong'),track=make(item,'div'),fill=make(track,'i'),reason=make(item,'small');
    return {value,reason,fill};
  });
  // Use a single read-only request per profile and speed. Stop asking for
  // further estimates when the panel closes or initialization begins.
  const compare=node('compareHomes'), plans=new Map();
  let criteria='',planKey='',revision=0,timer,comparison=0,compareTimer,choices=[],speedValue;
  function forecast(profile){
    const key=profile.id;
    if(!plans.has(key)){
      const request=api('home/travel',{home_profile:key,home_revision:profile.revision,jog_speed_cm_s:speedValue});
      plans.set(key,request);
      request.catch(()=>{if(plans.get(key)===request)plans.delete(key);});
    }
    return plans.get(key);
  }
  async function compareAll(){
    const id=++comparison;
    node('homeRows').replaceChildren();
    label('compareProgress','');
    if(!compare.open || compare.hidden)return;
    const rows=choices.map(profile=>{
      const button=make(node('homeRows'),'button');
      button.type='button';button.disabled=true;
      button.setAttribute('aria-pressed',String(profile.id===node('home').value));
      make(button,'strong',profile.name);
      const note=make(button,'small','计算中…');
      button.onclick=()=>{
        const home=node('home');
        if(home.disabled || comparison!==id || home.value===profile.id)return;
        home.value=profile.id;
        home.dispatchEvent(new Event('change',{bubbles:true}));
        for(const row of rows)row.button.setAttribute('aria-pressed',String(row.profile.id===home.value));
      };
      return {button,profile,note};
    });
    let done=0;
    for(const {button,profile,note} of rows){
      if(id!==comparison || !compare.open)return;
      try{
        const data=await forecast(profile);
        if(id!==comparison)return;
        for(const [key,title] of directions){
          const cell=make(button,'span',title+' ');
          make(cell,'b',(data.directions[key].mm/10).toFixed(1));
        }
        const y=data.y_per_100mm;
        text(note,'前进先到 '+data.directions.forward.reason+(Number.isFinite(y)?
          ' · 每前进 10 cm，Y 变化 '+(y>0?'+':'')+y.toFixed(1)+' mm':''));
        button.disabled=false;
      }catch(e){
        if(id!==comparison)return;
        text(note,e.message);
      }
      label('compareProgress',(++done)+' / '+rows.length);
    }
  }
  compare.ontoggle=()=>{clearTimeout(compareTimer);compareAll();};
  function showPlan({controller,online,home,homes,speed,scanning,busy}){
    const available=online && !controller?.running && home?.id && !scanning;
    const next=available?JSON.stringify([speed,homes.map(h=>[h.id,h.revision,h.degrees]),controller.screen_geometry,
      controller.zero_model_joints,controller.screen_payload]):'';
    const key=available?home.id+next:'';
    node('plan').hidden=!available;
    const hideComparison=!available || busy || homes.length<2;
    if(next!==criteria || compare.hidden!==hideComparison){
      if(next!==criteria){
        criteria=next;plans.clear();speedValue=speed;choices=homes;
      }
      compare.hidden=hideComparison;
      if(compare.hidden)compare.open=false;
      ++comparison;clearTimeout(compareTimer);
      node('homeRows').replaceChildren();label('compareProgress','');
      if(compare.open)compareTimer=setTimeout(compareAll,350);
    }
    if(key===planKey)return;
    for(const [i,button] of Array.from(node('homeRows').children).entries())
      button.setAttribute('aria-pressed',String(choices[i]?.id===home?.id));
    planKey=key;
    const request=++revision;
    clearTimeout(timer);
    if(!available)return;
    label('planLabel','正在预估');
    node('planLabel').dataset.tone='notice';
    label('planNote','模拟从「'+home.name+'」出发的行程，不连接机械臂。');
    for(const b of bars){text(b.value,'—');text(b.reason,'计算中');b.fill.style.transform='scaleX(0)';}
    timer=setTimeout(async()=>{
      try{
        const data=await forecast(home);
        if(request!==revision)return;
        const rows=directions.map(([k])=>data.directions[k]);
        const peak=Math.max(100,...rows.map(r=>r.mm));
        bars.forEach(({value,reason,fill},i)=>{
          const r=rows[i];
          text(value,(r.mm/10).toFixed(1)+' cm');text(reason,r.reason);
          fill.style.transform='scaleX('+Math.max(0,Math.min(1,r.mm/peak))+')';
        });
        const roll=data.roll.available?'J6 转 '+(data.roll.degrees>0?'+':'')+data.roll.degrees+
          '° 时最低净空约 '+data.roll.gap_mm+' mm':data.roll.reason;
        label('planLabel','离线估算 · '+measured(data));
        node('planLabel').dataset.tone=data.roll.available?'notice':'warning';
        label('planNote',roll+'。从零位到起点的估算最低净空为 '+data.path_gap_mm+
          ' mm。转向或带载后行程会变化，请现场核对线缆和障碍物。');
      }catch(e){
        if(request!==revision)return;
        for(const b of bars)text(b.reason,'未计算');
        label('planLabel','无法预估');node('planLabel').dataset.tone='warning';
        label('planNote',e.message);
      }
    },300);
  }
  const fields=['有效帧率','目标帧龄','反馈延迟','最低净空'].map(title=>{
    const box=make(node('vitals'),'div');
    make(box,'span',title);
    return make(box,'strong');
  });
  const cells=Array.from({length:6},(_,i)=>{
    const row=make(node('motorRows'),'tr');
    make(row,'th','J'+(i+1)).scope='row';
    return Array.from({length:4},()=>make(row,'td'));
  });
  function health({active,current,measured:actual,state,controller}){
    node('health').hidden=!active;
    if(!active)return;
    const s=current?state:{},a=actual?s:{};
    const temp=a.mos_c?.length?Math.max(...a.mos_c):null;
    const currentFrame=s.visible || s.obs_stale;
    const values=[fmt(s.fresh_fps,1,' fps'),fmt(currentFrame?s.obs_age_ms:null,0,' ms'),
      fmt(a.feedback_age_ms!==''?Number(a.feedback_age_ms):null,1,' ms'),fmt(a.table_gap_mm,0,' mm')];
    fields.forEach((field,i)=>text(field,values[i]));
    fields[1].classList.toggle('warn',!!s.obs_stale);
    fields[3].classList.toggle('warn',a.table_gap_mm<=controller?.screen_geometry?.clearance_mm);
    label('healthStatus',!actual?'等待实测':temp==null?'实测反馈':'最高温度 '+fmt(temp,1,'°C'));
    node('healthStatus').dataset.tone=!actual || temp>=115?'warning':'good';
    label('feedbackSummary',Number(a.feedback_rate_hz)>0?'采样 '+fmt(Number(a.feedback_rate_hz),0,' Hz'):'');
    if(node('motorDetails').open){
      cells.forEach(([t,q,v,d],i)=>{
        text(t,fmt(a.mos_c?.[i],1));text(q,fmt(a.torque_nm?.[i],2));
        text(v,fmt(a.velocity?.[i]*deg,1));
        text(d,fmt((a.joints?.[i]-a.q_fb_cmd?.[i])*deg,2));
        t.classList.toggle('warn',a.mos_c?.[i]>=115);
      });
    }
    const details=[];
    if(Number.isFinite(s.detection_fps))details.push('检测 '+fmt(s.detection_fps,1,' fps'));
    if(Number.isFinite(s.frame_expirations))details.push('过期 '+s.frame_expirations+' 帧');
    if(a.lowest_part)details.push(measured(controller.screen_geometry)+' · '+a.lowest_part+'最低');
    label('healthNote',details.join('　'));
  }

  const menu=node('subject');
  let frame=null, canSelect=false, press=null, menuKey='', session=null, pending=null;
  function showFaces(info){
    const {controller,state,active,current,online,measured:actual,busy,hasFrame}=info;
    if(session!==controller?.started_at){
      session=controller?.started_at; pending=press=null;
    }
    const s=current?state:{};
    const enabled=active && online && Number.isInteger(s.face_lock);
    node('faceChoice').hidden=!enabled;
    const lock=s.face_lock||0;
    const eligible=enabled && actual && controller.ready && !controller.stopping && !busy &&
      !s.phase && !s.servo_failed && !['rolling','distance_move'].includes(s.motion_mode);
    if(pending && (performance.now()-pending.time>1500 || lock===pending.id)){
      if(lock!==pending.id)label('message','选人超时，请核对当前目标。');
      pending=null;
    }
    canSelect=!!(eligible && !pending && hasFrame && frame && performance.now()-frame.at<350);
    node('autoFace').hidden=!lock;
    node('autoFace').disabled=!eligible || !!pending;
    node('assist').hidden=!(enabled && lock && controller.camera_model==='d435i');
    if(!enabled)return;
    const ids=canSelect?faceOrder(frame):[];
    const signature=JSON.stringify([ids,lock]);
    if(menuKey!==signature && document.activeElement!==menu){
      const visible=new Set(ids);
      if(lock)visible.add(lock);
      menu.replaceChildren(new Option('自动 · 最近人脸','0'),...Array.from(visible,(id,index)=>{
        const where=ids.length>1 && index<ids.length?'左起第'+(index+1)+'张': '锁定';
        return new Option((id===lock?'已锁定':where)+' · #'+id,String(id));
      }));
      menu.value=String(lock);
      menuKey=signature;
    }
    menu.disabled=!eligible || !!pending || !ids.length;
    canvas.style.cursor=ids.length?'pointer':'default';
    label('selectHint',pending?'正在选择目标…':lock?
      (s.visible && lock===s.face_id?'已锁定 #'+lock+' · 可点选其他人脸':'锁定目标不可见，点选新目标或恢复自动'):
      ids.length?'点选人脸框可锁定，切换后重新确认偏移':'等待有效人脸和深度');
  }
  async function choose(id){
    if(pending || (id && (!canSelect || !frame || performance.now()-frame.at>=350 ||
       !frame.boxes.some(b=>b[0]===id))))return;
    const request=pending={id,time:performance.now()};
    try{
      await select(id,session);
    }catch(e){
      if(pending===request){pending=null;label('message',e.message);}
    }finally{menuKey='';}
  }
  function hit(event){
    return canSelect && frame && faceAtPoint(canvas.getBoundingClientRect(),event.clientX,event.clientY,frame);
  }
  canvas.addEventListener('pointerdown',e=>{
    press=e.isPrimary && e.button===0?{id:hit(e),x:e.clientX,y:e.clientY,session}:null;
  });
  canvas.addEventListener('pointercancel',()=>{press=null;});
  canvas.addEventListener('click',e=>{
    canvas.focus({preventScroll:true});
    const p=press;press=null;
    if(p?.id && p.session===session && p.id===hit(e) && Math.hypot(p.x-e.clientX,p.y-e.clientY)<8)choose(p.id);
  });
  menu.addEventListener('change',()=>{
    const id=Number(menu.value);
    canvas.focus({preventScroll:true});
    menuKey='';choose(id);
  });
  node('autoFace').onclick=()=>choose(0);
  node('viewDistance').addEventListener('change',()=>canvas.focus({preventScroll:true}));
  return {
    frame(value){frame=value;},
    update(info){showPlan(info);health(info);showFaces(info);}
  };
}

if(typeof module!=='undefined')module.exports={faceAtPoint,faceOrder};

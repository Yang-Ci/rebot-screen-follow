'use strict';
(()=>{
  const el=id=>document.getElementById(id), panel=el('logReview'), file=el('logFile');
  const plot=el('trace'), ink=plot.getContext('2d');
  const base=document.createElement('canvas'),ctx=base.getContext('2d');
  const degree=n=>Number.isFinite(n)?n.toFixed(2)+'°':'—';
  const modes={hold:'保持位置',paused:'已暂停',braking:'平滑停止',confirming:'确认偏移',
    following:'跟随中',waiting_frame:'等待新帧',waiting_feedback:'等待反馈',turn_limit:'转向受限',
    rolling:'J6 旋转',roll_done:'J6 到位',roll_limit:'J6 受限',jog_forward:'前进',jog_back:'后退',
    jog_up:'上升',jog_down:'下降',jog_limit:'移动受限',distance_wait:'确认距离',
    distance_move:'调距中',distance_stop:'调距停止',standby:'待机'};
  let log=null,view=null,cursor=0,axis=3,playing=false,last=0,frame;
  const text=(id,value)=>{el(id).textContent=value;};
  const left=60,right=18,top=18,bottom=34;
  function graph(){
    const {rows,duration}=log, width=plot.clientWidth,height=plot.clientHeight;
    const span=Math.min(Number(el('logWindow').value)||duration,duration);
    const start=Math.max(0,Math.min(cursor-span*.5,duration-span)),end=start+span;
    const first=ScreenLog.indexAt(rows,start),stop=Math.min(rows.length,ScreenLog.indexAt(rows,end)+2);
    const scale=Math.min(devicePixelRatio,2),style=getComputedStyle(plot);
    const color=name=>style.getPropertyValue('--'+name).trim();
    plot.width=base.width=width*scale;plot.height=base.height=height*scale;
    ctx.setTransform(scale,0,0,scale,0,0);
    const w=width-left-right,h=height-top-bottom;
    let lo=Infinity,hi=-Infinity;
    for(let i=first;i<stop;i++)for(const v of [rows[i].cmd[axis],rows[i].actual[axis]]){
      if(v!==null){lo=Math.min(lo,v);hi=Math.max(hi,v);}
    }
    if(!Number.isFinite(lo)){lo=-1;hi=1;}
    const pad=Math.max(.1,(hi-lo)*.08);
    lo-=pad;hi+=pad;
    const x=t=>left+(t-start)*w/span,y=a=>top+(hi-a)*h/(hi-lo);
    ctx.strokeStyle=color('graphite');ctx.fillStyle=color('muted');
    ctx.font='12px system-ui';ctx.textAlign='right';
    for(let i=0;i<=4;i++){
      const py=top+h*i/4;
      ctx.beginPath();ctx.moveTo(left,py);ctx.lineTo(width-right,py);ctx.stroke();
      ctx.fillText((hi-(hi-lo)*i/4).toFixed(hi-lo<2?2:1)+'°',left-8,py+4,left-10);
    }
    const divisions=Math.max(1,Math.floor(w/100));
    for(let i=0;i<=divisions;i++){
      ctx.textAlign=i===0?'left':i===divisions?'right':'center';
      ctx.fillText((start+span*i/divisions).toFixed(span<=5?2:1)+' s',left+w*i/divisions,height-10);
    }
    ctx.save();ctx.beginPath();ctx.rect(left,top,w,h);ctx.clip();
    for(const key of ['cmd','actual']){
      ctx.beginPath();ctx.lineWidth=key==='cmd'?2:2.5;
      ctx.strokeStyle=color(key==='actual'?'trace':'warm');
      ctx.setLineDash(key==='cmd'?[7,4]:[]);
      let prev=null;
      for(let i=first;i<stop;i++){
        const row=rows[i],angle=row[key][axis];
        if(angle===null){prev=null;continue;}
        if(prev===null || row.t-prev>ScreenLog.gap)ctx.moveTo(x(row.t),y(angle));
        else ctx.lineTo(x(row.t),y(angle));
        prev=row.t;
      }
      ctx.stroke();
    }
    ctx.restore();
    view={x,y,scale,start,end,w,h,marker:color('ink'),measured:color('trace')};
  }
  function draw(t){
    const {rows,duration,events}=log;
    cursor=Math.max(0,Math.min(t,duration));
    if(!view || cursor<view.start || cursor>view.end+1e-8)graph();
    const {scale,x,y,h,marker,measured}=view,px=x(cursor);
    const row=ScreenLog.sampleAt(rows,cursor),actual=row?.actual[axis],cmd=row?.cmd[axis];
    ink.setTransform(1,0,0,1,0,0);ink.clearRect(0,0,plot.width,plot.height);ink.drawImage(base,0,0);
    ink.setTransform(scale,0,0,scale,0,0);
    ink.strokeStyle=marker;ink.lineWidth=1.2;
    ink.beginPath();ink.moveTo(px,top-4);ink.lineTo(px,top+h+4);ink.stroke();
    if(Number.isFinite(actual)){
      ink.fillStyle=measured;ink.beginPath();ink.arc(px,y(actual),4.5,0,Math.PI*2);ink.fill();
    }
    text('logActual',degree(actual));text('logCommand',degree(cmd));
    text('logDiff',degree(Number.isFinite(actual)&&Number.isFinite(cmd)?actual-cmd:null));
    text('logTime',cursor.toFixed(3)+' / '+duration.toFixed(3)+' s');
    text('logPhase',row?(Object.hasOwn(modes,row.mode)?modes[row.mode]:row.mode):'记录中断');
    const latest=events.length && events[0].t<=cursor+1e-8?ScreenLog.indexAt(events,cursor):-1;
    const current=events[latest],next=events[latest+1];
    const prev=current && current.t<cursor-1e-8?current:events[latest-1];
    const age=Number.isFinite(row?.age)?' · 反馈 '+row.age.toFixed(1)+' ms':'';
    const reason=!row?'此段没有连续记录':row.reason || (current && current.t===cursor?current.label:'');
    text('logEvent',(reason || (next?'下一事件 '+next.t.toFixed(3)+' s · '+next.label:'没有后续事件'))+age);
    for(const [id,event] of [['logPrev',prev],['logNext',next]]){
      el(id).disabled=!event;
      el(id).onclick=event?()=>locate(event.t):null;
    }
    el('logSeek').value=cursor;
    el('logSeek').style.setProperty('--progress',100*cursor/duration+'%');
  }
  function tick(now){
    if(!playing)return;
    draw(cursor+Math.min(100,Math.max(0,now-last))/1000);last=now;
    if(cursor>=log.duration)play(false);
    else frame=requestAnimationFrame(tick);
  }
  function play(value){
    playing=value;cancelAnimationFrame(frame);
    text('logPlay',value?'暂停':'播放');
    if(playing){
      if(cursor>=log.duration)draw(0);
      last=performance.now();frame=requestAnimationFrame(tick);
    }
  }
  function locate(t){play(false);draw(t);}
  function refresh(){view=null;if(log)draw(cursor);}
  function selectAxis(){
    axis=Number(el('logAxis').value)-1;
    const peak=log.peak[axis];
    text('peak',peak?'最大差值 '+degree(peak.value)+' ↗':'没有可比数据');
    el('peak').disabled=!peak;el('peak').onclick=peak?()=>locate(peak.t):null;
    refresh();
  }
  function show(data,name){
    play(false);log=data;cursor=0;view=null;
    document.querySelector('.theatre').hidden=el('chapters').hidden=el('demoNote').hidden=!!data;
    panel.hidden=el('restoreDemo').hidden=!data;
    text('logStatus',name||'选择跟随 CSV 或回零 LOG。文件只在本页读取。');
    if(!data)return;
    window.dispatchEvent(new Event('rebot-log-open'));
    const zero=log.format==='zero',axes=zero?[2,3,4]:[1,2,3,4,5,6];
    text('logKind',zero?'回零记录 · J2 至 J4':'跟随记录 · 六轴');
    el('logSeek').max=log.duration;
    el('logAxis').replaceChildren(...axes.map(i=>new Option('J'+i,i,false,i===4)));
    const basis=zero?'按回零日志中同一行的角度比较。记录止于失能前。':
      log.paired && log.paired===log.compared?'采用反馈采样时配对的指令角。':
      '部分记录未配对，使用当行指令近似比较，差值可能包含采样延迟。';
    text('logInfo',log.rows.length+' 条记录 · '+log.missing+' 条反馈不完整 · '+log.events.length+
      ' 个事件。'+basis+' 时间从首条记录算起。实测曲线断开表示反馈缺失或记录间隔超过 100 ms。');
    selectAxis();
    el('logAxis').focus({preventScroll:true});
  }
  el('logAxis').onchange=selectAxis;
  el('logWindow').onchange=refresh;
  el('logPlay').onclick=()=>play(!playing);
  el('logSeek').oninput=e=>locate(Number(e.target.value));
  plot.onclick=e=>{if(view)locate(view.start+Math.min(1,Math.max(0,(e.offsetX-left)/view.w))*(view.end-view.start));};
  el('chooseLog').onclick=()=>file.click();
  el('restoreDemo').onclick=()=>{show(null);el('chooseLog').focus();};
  file.onchange=async()=>{
    const selected=file.files[0];if(!selected)return;
    play(false);file.value='';
    el('chooseLog').disabled=el('restoreDemo').disabled=true;
    text('logStatus','正在本机读取…');
    try{show(await ScreenLog.read(selected),selected.name);}
    catch(error){show(null);text('logStatus',error.message || '无法读取日志。');}
    finally{el('chooseLog').disabled=el('restoreDemo').disabled=false;}
  };
  new ResizeObserver(refresh).observe(plot);
  window.addEventListener('rebot-theme',refresh);
  document.addEventListener('visibilitychange',()=>{if(document.hidden)play(false);});
})();

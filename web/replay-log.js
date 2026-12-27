'use strict';
// Local files only. No network access, storage or robot commands in this reader.
const ScreenLog=(()=>{
  const maxBytes=64*1024*1024, gap=.1, degrees=180/Math.PI;
  const axes=[1,2,3,4,5,6];
  const numeric=s=>typeof s==='string' && s.trim() && Number.isFinite(+s) ? +s : null;
  const safeAngle=(v,scale=1)=>v!==null && Math.abs(v*scale)<=720 ? v*scale : null;
  const hasGaps=(values,active)=>active.some(j=>values[j-1]===null);
  const zeroPattern=/\[回零诊断\] t=([\d.]+)s (.{1,64}?) J2\/J3\/J4 指令°=(\[[^\]]+\]|None) 反馈°=(\[[^\]]+\]|None)/;
  function zeroAngles(text){
    const parts=text.slice(1,-1).split(',');
    const q=axes.map(()=>null);
    if(parts.length===3)parts.forEach((v,i)=>q[i+1]=safeAngle(numeric(v)));
    return q;
  }
  // csv.DictWriter quotes commas, double quotes and embedded newlines.
  function csv(text){
    if(!text.includes('"'))return text.split(',');
    const fields=[];
    let value='',quoted=false;
    for(let i=0;i<text.length;i++){
      const c=text[i];
      if(c==='"'){
        if(quoted && text[i+1]==='"'){value+='"';i++;}
        else quoted=!quoted;
      }else if(!quoted && c===','){
        fields.push(value);value='';
      }else value+=c;
    }
    if(quoted)return null;
    fields.push(value);return fields;
  }
  function servoReader(header){
    const at=Object.fromEntries(header.map((field,index)=>[field,index]));
    const cols=key=>axes.map(i=>at[key+i]);
    const cmd=cols('q_cmd_'),act=cols('q_act_'),paired=cols('q_fb_cmd_');
    if(!['host_time','fb_valid'].every(key=>Number.isInteger(at[key])) ||
        !cmd.concat(act).every(Number.isInteger) || new Set(header).size!==header.length)
      throw Error('缺少时间戳或六轴指令与反馈列，请选择 servo CSV。');
    return values=>{
      if(header.length!==values.length)throw Error('CSV 有不完整的记录，请使用已写完的文件。');
      const q=(columns,valid=true)=>columns.map(i=>valid?safeAngle(numeric(values[i]),degrees):null);
      const valid=values[at.fb_valid]==='1',actual=q(act,valid);
      const sameTick=q(paired,valid);
      const matched=!hasGaps(sameTick,axes);
      const mode=values[at.motion_mode] || '记录';
      const reason=values[at.error] || (mode.includes('limit') && (values[at.depth_source] || '运动受限')) ||
        (values[at.obs_stale]==='1' && '目标过期') ||
        (numeric(values[at.prev_skipped_ticks])>0 && '控制跳帧') || '';
      return {t:numeric(values[at.host_time]),mode:mode.slice(0,50),reason:reason.slice(0,100),actual,
        cmd:matched?sameTick:q(cmd,values[at.q_cmd_valid]!=='0'),matched,
        age:numeric(values[at.fb_age_ms])};
    };
  }
  async function read(file){
    if(!file || !file.size || file.size>maxBytes)throw Error('请选择非空日志，最大 64 MiB。');
    const rows=[],events=[],peak=axes.map(()=>null);
    let format,parse,base,missing=0,paired=0,compared=0,carry='',quoted='';
    function record(sample){
      const prev=rows.at(-1);
      if(sample.t===null || sample.t<0)throw Error('日志时间无效。');
      base??=sample.t;
      sample.t-=base;
      if(prev && sample.t<prev.t)throw Error('时间倒退，请一次只选同一轮的记录。');
      if(rows.length>=200000)throw Error('记录超过 20 万行，请截取单次测试片段。');
      const active=format==='zero'?[2,3,4]:axes;
      const lost=hasGaps(sample.actual,active);
      if(lost)missing++;
      let comparable=false;
      for(const j of active){
        const i=j-1,actual=sample.actual[i],cmd=sample.cmd[i];
        if(actual===null || cmd===null)continue;
        comparable=true;
        const difference=Math.abs(actual-cmd);
        if(peak[i]===null || difference>peak[i].value)peak[i]={value:difference,t:sample.t};
      }
      if(comparable){compared++;if(sample.matched)paired++;}
      if(lost)sample.reason='反馈缺失'+(sample.reason?' · '+sample.reason:'');
      const interruption=prev && sample.t-prev.t>gap;
      if(interruption || (sample.reason && sample.reason!==prev?.reason) ||
         (format==='zero' && sample.mode!==prev?.mode))
        events.push({t:sample.t,label:interruption?'记录中断':sample.reason||sample.mode});
      rows.push(sample);
    }
    function line(text){
      if(!text && !quoted)return;
      if(text.length+quoted.length>65536)throw Error('日志单行过长。');
      if(!format)format=text.startsWith('host_time,')?'servo':'zero';
      if(format==='zero'){
        const match=zeroPattern.exec(text);
        if(match)record({t:numeric(match[1]),mode:match[2],cmd:zeroAngles(match[3]),
          actual:zeroAngles(match[4]),reason:'',age:null,matched:false});
        return;
      }
      const content=quoted+text,values=csv(content);
      if(!values){quoted=content+'\n';return;}
      quoted='';
      if(!parse)parse=servoReader(values);
      else record(parse(values));
    }
    // Read in bounded chunks and yield between chunks, including for a long session.
    const decoder=new TextDecoder('utf-8',{fatal:true}),chunk=512*1024;
    for(let offset=0;offset<file.size;offset+=chunk){
      const bytes=await file.slice(offset,offset+chunk).arrayBuffer();
      const lines=(carry+decoder.decode(bytes,{stream:offset+chunk<file.size})).split(/\r?\n/);
      carry=lines.pop();
      if(carry.length>65536)throw Error('无法识别日志行。');
      for(const text of lines)line(text);
    }
    if(carry)line(carry);
    if(quoted)throw Error('CSV 的引号未闭合，请检查文件是否完整。');
    if(rows.length<2 || !(rows.at(-1).t>0))throw Error('未找到有效轨迹，请选 servo CSV 或包含回零诊断的控制台日志。');
    return {rows,events,peak,missing,format,paired,compared,duration:rows.at(-1).t};
  }
  function indexAt(rows,t){
    let lo=0,hi=rows.length;
    while(lo<hi){
      const mid=(lo+hi)>>1;
      if(rows[mid].t<=t+1e-8)lo=mid+1;
      else hi=mid;
    }
    return Math.max(0,lo-1);
  }
  function sampleAt(rows,t){
    const row=rows[indexAt(rows,t)];
    // Do not bridge telemetry gaps or replace missing measurements with commands.
    return t-row.t>gap || t<0 ? null : row;
  }
  return {read,indexAt,sampleAt,gap};
})();
if(typeof module!=='undefined')module.exports=ScreenLog;

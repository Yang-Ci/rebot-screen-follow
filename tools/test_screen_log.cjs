const test=require('node:test');
const assert=require('node:assert/strict');
const {Blob}=require('node:buffer');
const {read,indexAt,sampleAt}=require('../web/replay-log.js');
const file=data=>new Blob([data]);
const joints=key=>Array.from({length:6},(_,i)=>key+(i+1)).join(',');
const header=['host_time','fb_valid','q_cmd_valid','motion_mode','error',joints('q_cmd_'),joints('q_act_'),joints('q_fb_cmd_')].join(',');
const six=v=>Array(6).fill(v).join(',');
const servo=(t,options={})=>{
  const {valid=1,cmd=1,paired='',error='',actual=.2}=options;
  return [t,valid,cmd,'following',error,six(.5),six(actual),six(paired)].join(',');
};
const zero=(t,phase,fb)=>'[回零诊断] t='+t+'s '+phase+' J2/J3/J4 指令°=[0, 0.04, -1.3] 反馈°='+fb;

test('only actual finite angles are measurements, and paired commands win',async()=>{
  const log=await read(file(['\ufeff'+header,servo(1000,{paired:.3}),servo(1000.01,{valid:0}),
    servo(1000.03,{actual:NaN}),servo(1000.04,{cmd:0})].join('\r\n')));
  assert.equal(log.missing,2);assert.equal(log.events.length,1);
  assert.equal(log.rows[1].actual[2],null);assert.equal(log.rows[2].actual[4],null);
  assert.equal(log.rows[3].cmd[3],null);assert.equal(log.paired,1);
  assert.ok(Math.abs(log.peak[4].value-.1*180/Math.PI)<1e-8);
});

test('handle doubled quotes, embedded lines, large gaps and duplicate times',async()=>{
  const err='"等待,""角度""\n缺失"';
  const log=await read(file([header,servo(10,{error:err}),servo(10.4),servo(10.4,{valid:0})].join('\n')));
  assert.equal(log.events[0].label,'等待,"角度"\n缺失');
  assert.equal(sampleAt(log.rows,.2),null);
  assert.equal(indexAt(log.rows,.4),2);
  assert.equal(sampleAt(log.rows,.4).actual[1],null);
});

test('support return diagnostics in degrees, no fake J1/J5/J6 values',async()=>{
  const log=await read(file(['[无关] 其他日志',zero(.1,'交接','None'),zero(.12,'回零途中','[0, None, -1.1]'),
    zero(.3,'最后零位指令','[.2, .4, .2]'),zero(.3,'准备失能','[.2,.4,.25]')].join('\n')));
  assert.equal(log.format,'zero');assert.equal(log.peak[3].value,1.55);
  assert.equal(log.peak[4],null);assert.equal(log.missing,2);
  assert.equal(sampleAt(log.rows,.2).mode,'准备失能');
  assert.deepEqual(log.rows[1].actual,[null,0,null,-1.1,null,null]);
});

test('reject malformed or incomplete data and concatenated sessions',async()=>{
  for(const data of ['', 'host_time,error\n1,a\n2,b', [header,servo(1),'2,1'].join('\n'),
    [header,servo(2),servo(1)].join('\n'),[header,servo('NaN'),servo(1)].join('\n'),
    [header,servo(1),servo(2),'"unclosed'].join('\n')]){
    await assert.rejects(read(file(data)));
  }
  await assert.rejects(read({size:65*1024*1024}));
});

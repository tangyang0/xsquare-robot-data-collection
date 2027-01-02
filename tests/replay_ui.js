// node tests/replay_ui.js — run only the button handlers, with no robot or network.
const assert = require('node:assert/strict')
const vm = require('node:vm')
const html = require('node:fs').readFileSync(__dirname+'/../web/replay.html','utf8')
const times = require('../config/replay_limits.json').browser_ms
const script = html.slice(html.indexOf('const replayButton='),html.indexOf('function pause()'))
  .replace('__REPLAY_BROWSER_MS__', JSON.stringify(times))
const defaultMode = vm.runInNewContext(script.slice(script.indexOf('function defaultReplayMode'),script.indexOf('async function motionRequest'))+';defaultReplayMode')
assert.equal(defaultMode({profile:'desktop',end_pose:true}),'end_pose')
assert.equal(defaultMode({profile:'desktop',end_pose:false}),'joint_pos')
assert.equal(defaultMode({profile:'wheeled',end_pose:true}),'end_pose')
assert.equal(defaultMode({profile:'wheeled'}),'joint_pos')
assert.ok(!html.includes('末端位姿（实验）'))
const tick = () => new Promise(resolve=>setImmediate(resolve))
async function scenario(mode){
 const nodes={},events={},calls=[]
 const listeners={addEventListener:(name,fn)=>events[name]=fn}
 const $=id=>nodes[id]??={...listeners,setAttribute(){}}
 $('replayMode').value=['run','wheel'].includes(mode)?'end_pose':'joint_pos'
 let reply
 const check=new Promise(resolve=>reply=resolve)
 const fetch=async(url,opt)=>{
  const {cmd,confirmed}=JSON.parse(opt.body)
  assert.equal(JSON.parse(opt.body).mode,$('replayMode').value)
  calls.push(cmd)
  if(cmd==='physical_start')assert.equal(confirmed,true)
  if(cmd==='physical_hold')assert.equal(JSON.parse(opt.body).ticket,'example')
  return {ok:true,json:()=>cmd==='physical_check'?check:{active:true}}
 }
 vm.runInNewContext(script,{$,window:listeners,document:{...listeners,hasFocus:()=>true},fetch,AbortSignal,setTimeout,clearTimeout,data:{profile:mode==='wheel'?'wheeled':'desktop'},idx:0,jump(){}})
 const click=()=>$('physical').onclick({isTrusted:true,detail:1})
 const down=click()
 assert.equal($('replayMode').disabled,true)
 assert.equal($('physical').textContent,'停止复现')
 if(mode==='cancel')await click()
 reply(mode==='blocked'?{reasons:['故障']}:{ticket:'example',switch_teach:mode==='wheel'})
 await down
 await tick()
 if(['run','wheel'].includes(mode))await click()
 if(mode==='blur')events.blur()
 if(mode==='escape')events.keydown({key:'Escape',preventDefault(){}})
 assert.equal($('physical').textContent,'真机复现')
 assert.deepEqual(calls,mode==='wheel'?['physical_check','physical_switch','physical_start','physical_hold','physical_stop']:['run','blur','escape'].includes(mode)?['physical_check','physical_start','physical_hold','physical_stop']:['physical_check'])
 assert.equal($('choose').disabled,false)
}
Promise.all(['wheel','cancel','blocked','run','blur','escape'].map(scenario)).catch(e=>{console.error(e);process.exitCode=1})

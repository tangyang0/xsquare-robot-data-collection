// node tests/wheeled_task_ui.js — run the wheeled page against a simulated /api.
const assert = require('node:assert/strict')
const vm = require('node:vm')
const html = require('node:fs').readFileSync(__dirname+'/../web/index.html','utf8')
const panel = html.split('id="panel">')[1].split('</article>')[0]
assert.deepEqual([...panel.matchAll(/<button [^>]*id="(\w+)"/g)].map(m=>m[1]),
  ['startTask','home','toggle','record','save','discard','cancel'])
assert.doesNotMatch(html,/id="reset"/)

const nodes = {}
for(const [,id] of html.matchAll(/id="(\w+)"/g)){
  nodes[id] = {style:{},click(){if(!this.disabled)return this.onclick()}}
}
const $ = id=>nodes[id]
Object.defineProperty($('cams'),'innerHTML',{set(value){
  for(const [,id] of value.matchAll(/id="(\w+)"/g))nodes[id]={style:{}}
}})
const calls = []
const ready = {hz:[],capture_task:'',issues:[],alerts:[],stationary:true,
  tele:{known:true,bound:true,powerOK:true,available:true,idle:true,masterReady:true}}
const task = {...ready,capture_task:'拿杯子'}
const recording = {...task,active:true,current_number:17,episode:'sample',tele:{...ready.tele,active:true,idle:false}}
const replies = [ready]
const ui = {
  crypto:{randomUUID:()=>'offline'},document:{getElementById:$,addEventListener(){}},
  localStorage:{getItem:()=>'',setItem(){}},setTimeout(){},AbortSignal,
  async fetch(url,options){
    calls.push(JSON.parse(options.body))
    const data = replies.shift()
    if(!data)throw Error('连接断开')
    return {status:200,json:async()=>data}
  }
}
const tick = ()=>new Promise(resolve=>setImmediate(resolve))
const status = data=>{replies.push(data);return ui.call()}
const key = code=>ui.onkeydown({code,target:{tagName:'BODY'}})
async function check(){
  vm.runInNewContext(html.split('<script>')[1].split('</script>')[0],ui)
  await tick()
  $('task').value='   '
  $('task').oninput()
  assert.ok($('startTask').disabled)
  $('task').value=' 拿杯子 '
  $('task').oninput()
  key('KeyR')
  assert.ok($('record').disabled && $('toggle').disabled)
  replies.push(task)
  await $('startTask').click()
  assert.deepEqual(calls.map(c=>c.cmd),['status','start_task'])
  assert.equal(calls[1].task,task.capture_task)
  assert.ok($('task').disabled && $('startTask').disabled && !$('toggle').disabled)

  for(const finish of ['save','discard']){
    replies.push(recording,task)
    key('KeyR')
    await tick()
    assert.equal(calls.at(-1).cmd,'cycle')
    assert.equal(calls.at(-1).task,task.capture_task)
    assert.ok($('toggle').disabled && $('record').disabled)
    assert.equal($('takeNo').textContent,'第 17 条')
    if(finish==='save')key('KeyS')
    else await $('discard').click()
    await tick()
    assert.equal(calls.at(-1).cmd,finish)
    assert.equal(calls.at(-1).episode,'sample')
    assert.ok(!$('record').disabled && $('task').disabled)
  }
  for(const data of [task,{...ready,tele:recording.tele}]){
    await status(data)
    replies.push(ready)
    await $('toggle').click()
    assert.equal(calls.at(-1).cmd,'end_task')
    assert.ok(!$('task').disabled && $('record').disabled)
  }
  await status(task)
  replies.push(task)
  await $('home').click()
  assert.equal(calls.at(-1).cmd,'home')
  $('raw').checked=true
  replies.push({...task,keep_raw_data:true})
  await $('raw').onchange()
  assert.equal(calls.at(-1).enabled,true)
  await status(recording)
  assert.ok($('raw').disabled && $('home').disabled)
  assert.equal($('replay').onclick(),false)
  const drift={...task,issues:['头部偏移'],ref:true,batch:'old',count:2}
  await status(drift)
  replies.push(drift,task,recording)
  await $('record').click()
  assert.deepEqual(calls.slice(-3).map(c=>c.cmd),['status','reset','cycle'])
  await status(drift)
  replies.push(drift,{...task,capture_task:'另一任务'})
  await $('record').click()
  assert.equal(calls.at(-1).cmd,'reset')
  assert.equal($('task').value,'另一任务')

  await status({...task,mine:true,stage:'回零中'})
  assert.ok(!$('cancel').hidden && $('record').disabled && $('toggle').disabled)
  replies.push(task)
  await $('cancel').click()
  assert.equal(calls.at(-1).cmd,'cancel')
  for(const data of [{...task,physical:true},{...task,tele:{...ready.tele,powerOK:false}},
    {...drift,stationary:false},{...drift,exporting:1},{error:'任务异常'},null]){
    await status(data)
    assert.ok($('record').disabled)
  }
  assert.ok($('startTask').disabled && $('toggle').disabled)
  assert.match($('note').textContent,/连接断开/)
  assert.equal(replies.length,0)
}
check().catch(e=>{console.error(e);process.exitCode=1})

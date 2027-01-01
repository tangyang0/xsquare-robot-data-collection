// Exercise the desktop controls with synthetic status and no browser network.
const vm=require('node:vm'), assert=require('node:assert/strict')
const html=require('node:fs').readFileSync(__dirname+'/../web/desktop.html','utf8')
const panel=html.split('id="panel">')[1].split('</article>')[0]
assert.deepEqual([...panel.matchAll(/<button [^>]*id="(\w+)"/g)].map(m=>m[1]),['startTask','home','endTeach','record','save','discard'])
const nodes={}, $=id=>nodes[id]
for(const [,id] of html.matchAll(/id="(\w+)"/g))
 nodes[id]={value:'',click(){if(!this.disabled)this.onclick({detail:1})},replaceChildren(){},append(){}}
const idle={capture_task:'',active:false,exporting:0,stream_names:[]}
const open={...idle,capture_task:'演示'}
const active={...open,active:true,current_number:17,task:'演示',episode:'abc'}
const calls=[],responses=[idle]
const visits=[]
const context={
 location:{assign:url=>visits.push(url)},
 document:{getElementById:$},localStorage:{getItem(){},setItem(){}},setTimeout(){},AbortSignal,
 async fetch(url,opts){
  calls.push(JSON.parse(opts.body))
  assert.ok(responses.length)
  return {ok:true,json:async()=>responses.shift()}
 }
}
const tick=()=>new Promise(resolve=>setImmediate(resolve))
async function run(){
 vm.runInNewContext(html.split('<script>')[1].split('</script>')[0],context)
 await tick()
 $('task').value='演示';$('task').oninput()
 assert.ok($('record').disabled)
 assert.ok($('home').disabled)
 $('record').click()
 responses.push(open);$('startTask').click();await tick()
 assert.ok($('task').disabled&&!$('record').disabled)
 assert.equal($('home').disabled,false)
 responses.push(open);$('home').click();await tick()
 assert.deepEqual(calls.at(-1),{cmd:'teach_home',task:'演示',confirmed:true})
 for(const end of ['save','discard']){
  responses.push(active,{...open,exporting:1,submitted:17,count:16,task_exporting:1})
  $('record').click();await tick()
  assert.ok($('record').disabled&&$('endTeach').disabled&&!$('save').disabled)
  assert.equal($('takeNo').textContent,'第 17 条')
  assert.equal($('replay').disabled,true)
  assert.ok($('home').disabled)
  const before=visits.length
  $('replay').click()
  assert.equal(visits.length,before)
  $(end).click();await tick()
  assert.equal($('takeNo').textContent,'')
  assert.match($('count').textContent,/已提交 17 条 · 已保存 16 条 · 转码中 1 条/)
  assert.equal($('replay').disabled,false)
  $('replay').click()
  assert.equal(visits.length,before+1)
  assert.equal(visits.at(-1),'/replay')
  assert.equal(calls.at(-1).episode,'abc')
  assert.ok(!$('record').disabled&&$('task').disabled)
 }
 responses.push(idle);$('endTeach').click();await tick()
 assert.ok($('record').disabled&&!$('task').disabled)
 assert.deepEqual(calls.map(c=>c.cmd),['status','start_task','teach_home','teach_record','save','teach_record','discard','teach_end'])
}
run().catch(e=>{console.error(e);process.exitCode=1})

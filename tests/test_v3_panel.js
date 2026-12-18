// Run from project root: node tests/test_v3_panel.js (Playwright + Chrome).
const {chromium}=require('playwright'),assert=require('node:assert/strict');
const {spawn}=require('node:child_process'),readline=require('node:readline');
const fs=require('node:fs');
(async()=>{
 const browser=await chromium.launch({channel:'chrome',headless:true});
 const child=spawn('python',['-B','-X','utf8','tests/v3_bridge.py'],{stdio:['pipe','pipe','inherit']});
 const lines=readline.createInterface({input:child.stdout})[Symbol.asyncIterator]();
 async function device(data){child.stdin.write(JSON.stringify(data)+'\n');return JSON.parse((await lines.next()).value)}
 try{
  const p=await browser.newPage({viewport:{width:390,height:844},reducedMotion:'reduce'});
  const errors=[];p.on('pageerror',e=>errors.push(e.message));
  await p.route('https://**',r=>r.abort());
  await p.evaluate(()=>{
   window.sent=[];window.cb={};
   window.mqtt={connect(url,config){window.model={url,config};return {connected:true,on(k,fn){cb[k]=fn},end(){},
    subscribe(list,fn){fn(null,list.map(()=>({qos:0})))},publish(topic,msg,opts){sent.push({topic,opts,data:JSON.parse(msg)})}}}};
  });
  await p.setContent(fs.readFileSync('desklight_v3.html','utf8').replace(/<script defer.*?<\/script>/,''));
  const text=id=>p.locator('#'+id).textContent();
  const take=async cmd=>{
   const packet=await p.evaluate(()=>sent.shift());assert.equal(packet?.data.cmd,cmd);
   assert.equal(packet.topic,'example/lamp/cmd');assert.deepEqual(packet.opts,{qos:0,retain:false});return packet.data;
  };
  const deliver=(data,kind='telemetry',retain=false)=>p.evaluate(({kind,data,retain})=>cb.message(prefix+'/'+kind,JSON.stringify(data),{retain}),{kind,data,retain});
  const ack=async cmd=>{const d=await device(await take(cmd));assert.equal(d.error,null);await deliver(d,'status');return d};
  assert.deepEqual(errors,[]);
  await p.getByRole('button',{name:'连接设置'}).click();await p.locator('#ctrlPass').fill('mock');
  await p.getByRole('button',{name:'连接云端'}).click();await p.evaluate(()=>cb.connect());
  assert.equal(await text('connBadge'),'等待台灯');
  const report=await device(await take('report'));
  await deliver(report,'status',true);assert.equal(await text('connBadge'),'等待台灯');
  await deliver(report,'status');assert.equal(await text('connBadge'),'台灯在线');
  assert.equal(await p.evaluate(()=>model.config.queueQoSZero),false);
  await p.locator('#btnPowerOn').click();assert.equal((await ack('power')).phase,'BASE');
  await deliver(await device({advance:4000}));assert.equal(await p.evaluate(()=>device.loop),1);
  const slider=p.locator('#briSlider');
  await slider.evaluate(el=>{el.value='37';el.dispatchEvent(new Event('input'))});
  assert.equal(await p.evaluate(()=>sent.length),1);
  assert.equal(await p.evaluate(()=>level),37/60);
  await slider.evaluate(el=>el.dispatchEvent(new Event('change')));
  const first=await ack('bri');assert.equal(first.loop,0);assert.equal(first.bri,37);assert.equal(await p.evaluate(()=>sent.length),0);
  const manual=await device({advance:2000});await deliver(manual);assert.equal(await slider.inputValue(),'37');
  await slider.evaluate(el=>{for(const n of [12,20,26,35]){el.value=n;el.oninput()}});
  assert.equal(await p.evaluate(()=>sent.length),1);
  assert.equal((await ack('bri')).bri,12);
  assert.equal(await slider.inputValue(),'35');
  await slider.evaluate(el=>{el.value=37;el.oninput();el.onchange()});
  assert.equal((await ack('bri')).bri,35);
  assert.equal(await slider.inputValue(),'37');
  assert.equal((await ack('bri')).bri,37);
  assert.equal(await p.evaluate(()=>sent.length),0);
  await deliver(await device({key:true}));assert.equal(await slider.inputValue(),'45');
  await deliver(manual);assert.equal(await slider.inputValue(),'45');
  assert.deepEqual(await p.locator('#luxSlider').evaluate(el=>[el.min,el.max,el.step]),['0','500','1']);
  await p.locator('#luxSlider').evaluate(el=>{el.value='290';el.dispatchEvent(new Event('change'))});
  assert.equal((await ack('target_lux')).target_lux,290);
  await p.locator('#luxSlider').evaluate(el=>{el.value='0';el.dispatchEvent(new Event('change'))});
  assert.equal((await ack('target_lux')).power,0);
  await p.locator('#btnPowerOff').click();assert.equal((await ack('power')).bri,0);
  await p.evaluate(()=>{lastLive-=9000;watchDevice()});assert.notEqual(await text('connBadge'),'台灯在线');
  await p.evaluate(()=>{cb.close();sent.length=0;cb.connect()});
  await deliver(await device({restart:true}));assert.equal(await text('connBadge'),'等待台灯');
  await ack('report');assert.equal(await text('connBadge'),'台灯在线');
  await p.locator('#demo').click();assert.equal(await text('connBadge'),'演示中');
  await p.locator('#btnLoop').click();assert.equal(await p.evaluate(()=>sent.length),0);
  assert.deepEqual(errors,[]);assert.ok(await p.evaluate(()=>document.documentElement.scrollWidth<=innerWidth));
  console.log('PASS: V3 mobile page <-> Python controller, mock MQTT, power / slider / key / target / stale / reconnect / demo');
 }finally{child.stdin.end();await browser.close()}
})().catch(err=>{console.error(err);process.exitCode=1});


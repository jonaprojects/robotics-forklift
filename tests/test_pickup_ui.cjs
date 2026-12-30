// Offline Motor Lab test. All HTTP and timers are simulated.
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');
const assert = require('node:assert/strict');
const html = fs.readFileSync(path.join(__dirname,'../forklift/templates/forklift.html'),'utf8');
const code = html.slice(html.indexOf('    const pickToggle ='), html.indexOf('    const mapCanvas ='));
const events = () => ({style:{},addEventListener(key,fn){this[key]=fn}});
async function test(reason) {
  const els = {}, window = events(), document = {...events(),getElementById(id) {
    assert.ok(html.includes('id="'+id+'"'), id);
    return els[id] ??= events();
  }};
  const calls=[], timers=new Map();
  let id=0; const pending=[];
  const ctx=vm.createContext({document,window,performance:{now:()=>0},
    emergencyStop:()=>{ctx.clearPickup();calls.push('estop')},
    postJson:async (url,m)=>{if(m.type==="pickup_arm")assert.ok(m.sensor_stop && m.clear_floor);calls.push(m.type);
      if(m.type==='pickup_hold'){
        assert.equal(m.seq,calls.length-1);
        if(reason==='delayed')await new Promise(resolve=>pending.push(resolve));
      }
      return {ok:true,token:'test'}},
    fetch:async url=>calls.push(url),
    setTimeout(fn,ms){timers.set(++id,{fn,ms});return id},clearTimeout(i){timers.delete(i)}});
  vm.runInContext(code,ctx);
  const ready=els['pick-clear'],btn=els['pick-toggle'];
  const trial={active:false, state:'IDLE', background:[1],target_x:123,center:120,target_name:'Orange',
    camera_id:32, expected_id:5,sensor_port:'in3',confirm_samples:3,final_limit:null,sensor_stop:true,
    final_timeout:null, final_speed:52, jaw:'Idle'};
  const status={connected:true,state:'idle',updated_at:Date.now()/1000,motors:{D:{speed:0,connected:true}},
    sensors:{pickup:trial,color:{connected:true,port:'in3',color_id:1,color_name:'Black'},
      nxtcam:{connected:true,tracking:true}}};
  const update=()=>ctx.pickupStatus({status});
  const click=()=>btn.click({isTrusted:true});
  ready.checked = /id="pick-clear"[^>]* checked/.test(html);
  assert.ok(ready.checked);
  update();
  assert(btn.disabled); click(); assert.equal(calls.length,0);
  trial.stable=true; update();
  assert.equal(els['pick-error'].textContent,'+3 px');
  assert.equal(calls.length,0);
  assert.equal(btn.disabled,false);
  click();await new Promise(resolve=>setImmediate(resolve));
  assert.equal(btn.textContent,'Stop pickup');
  const run=ms=>{const [k,t]=[...timers].find(([,t])=>t.ms===ms);timers.delete(k);t.fn()};
  run(0);await new Promise(resolve=>setImmediate(resolve));run(80);await new Promise(resolve=>setImmediate(resolve));
  Object.assign(trial,{state:'FINAL_STRAIGHT_APPROACH',active:true,target_x:null,error_px:-4,travel_deg:[60,61]});
  update();
  assert.equal(els['pick-phase'].textContent,trial.state);
  assert.equal(els['pick-travel'].textContent,'60° / 61°');
  assert.equal(els['pick-error'].textContent,'-4 px · last');
  assert.deepEqual(calls,['pickup_arm','pickup_hold','pickup_hold']);
  if(reason==='delayed'){
    run(80);assert.equal(calls.length,3);
    pending[1]();await new Promise(resolve=>setImmediate(resolve));
    run(80);assert.equal(calls.length,4);
    click();pending[0]();pending[2]();await new Promise(resolve=>setImmediate(resolve));
    run(80);assert.equal(calls.length,5);assert.equal(calls.at(-1),'/api/stop');
    console.log('delayed and reordered replies OK');return;
  }
  if(reason==='click')click();
  assert.equal(timers.size,1);
  assert.match(els['pick-limits'].textContent,/Sensor stop/);
  if(reason==='stale'){status.updated_at-=2;update();status.updated_at=Date.now()/1000;}
  if(reason==='disconnect')ctx.pickupStatus(null);
  if(reason==='blur')window.blur();
  if(reason==='space')window.keydown({code:'Space',preventDefault(){},stopImmediatePropagation(){}});
  if(reason==='stop')els['pick-stop'].click();
  assert.equal(calls.at(-1),['space','stop'].includes(reason)?'estop':'/api/stop');
  run(80);click();assert.equal(calls.length,4);assert.equal(btn.textContent,'Start pickup');
  assert(ready.checked);assert(btn.disabled);
  Object.assign(trial,{state:"STOPPED",active:false,target_x:120});
  update(); assert.equal(calls.length,4);assert(!btn.disabled);
  ready.checked=false;ready.change();click();assert.equal(calls.length,4);
  console.log(reason,'OK');
}
(async()=>{for(const r of ['delayed','click','stale','disconnect','blur','space','stop'])await test(r)})()
  .catch(err=>{console.error(err);process.exitCode=1});

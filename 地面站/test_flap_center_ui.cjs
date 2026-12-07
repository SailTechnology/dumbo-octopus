/* Regression: fresh JSON copies of a completed auto-center result must not
 * replace subsequent manual edits at either endpoint or neutral. No hardware. */
const assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs'),path=require('node:path');
const draft={channels:[{label:'R_Flap',parameters:{min_angle:1121,neutral:2856,max_angle:3857}}]};
const context={servoDraft:draft,selectedServo:0,state:{},document:{createElement(){throw Error('Automatic controls must not mount');}}};
vm.createContext(context);
vm.runInContext(fs.readFileSync(path.join(__dirname,'web/flap-center.js'),'utf8'),context);
context.mountFlapCenter({});
const completed={active:false,phase:'complete',result:{snapshot:{servo:0,parameters:{min_angle:1121,neutral:2856,max_angle:3857}}}};
for (const [field,value] of Object.entries({min_angle:1200,neutral:2800,max_angle:3700})) {
  draft.channels[0].parameters[field]=value;
  for(let poll=0;poll<5;poll++) {
    context.state.flap_center=JSON.parse(JSON.stringify(completed));
    context.updateFlapCenter();
    assert.equal(draft.channels[0].parameters[field],value);
  }
}
console.log('PASS: manual min/neutral/max survive repeated completed-result polls; automatic controls absent');

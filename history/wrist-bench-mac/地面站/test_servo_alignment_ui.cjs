const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const M=require('./web/motion-math.js');
const nodes=new Map([['servo-alignment',{innerHTML:'',querySelectorAll(){return []}}],['motion-channel-table',{innerHTML:''}]]);
const c=M.defaults();c.channel=[4,3,1,0];c.trim_us[3]=50;
const ctx={window:{addEventListener(){}},MotionMath:M,structuredClone,document:{addEventListener(){},querySelectorAll(){return []}},$:id=>nodes.get(id),setText(){},esc:s=>s,fmt:(v)=>v===null?'—':String(v),workspace:{servos:{channels:[]}},state:{},console};
vm.createContext(ctx);vm.runInContext(fs.readFileSync(__dirname+'/web/parameters.js','utf8'),ctx);vm.runInContext(fs.readFileSync(__dirname+'/web/motion.js','utf8'),ctx);
ctx.config=c;vm.runInContext('paramView={draft:config};renderServoAlignment();drawMotionValues([0,0,0],[1500,1500,1500,1650,1500],config,true);',ctx);
assert.ok(nodes.get('servo-alignment').innerHTML.includes('总行程 120°'));
assert.ok(nodes.get('servo-alignment').innerHTML.includes('左 Roll'));
assert.ok(nodes.get('servo-alignment').innerHTML.includes('S4'));
assert.ok(nodes.get('motion-channel-table').innerHTML.includes('<td>6</td>'));
assert.ok(!nodes.get('servo-alignment').innerHTML.includes('NaN'));
console.log('PASS alignment cards follow mapped channels and trim; table uses shared Flap angle conversion (6 degrees). DOM logic only.');



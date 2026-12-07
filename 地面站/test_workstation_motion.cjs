'use strict';
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {project} = require('./web/workstation-motion.js');

test('fresh offline state leaves all device links inactive', () => {
  const s=project();assert.equal(s.robot,false);assert.equal(s.beacon,false);assert.equal(s.recording,false);assert.match(s.robotLabel,/未连接/);
});
test('a stale connected flag outside live mode cannot animate the robot link', () => {
  for(const source of ['offline','replay','demo']) assert.equal(project({source,link:{connected:true}}).robot,false);
});
test('a live source still requires a fresh connected flag', () => {
  const lost=project({source:'live',link:{connected:false}});assert.equal(lost.robot,false);assert.match(lost.robotLabel,/无新数据/);
});
test('robot-only success leaves beacon independently offline', () => {
  const s=project({source:'live',link:{connected:true},beacon:{connected:false}});assert.equal(s.robot,true);assert.equal(s.beacon,false);assert.match(s.caption,/独立信标未连接/);
});
test('beacon-only success leaves robot independently offline', () => {
  const s=project({source:'offline',beacon:{connected:true,status:{running:false}}});assert.equal(s.robot,false);assert.equal(s.beacon,true);assert.equal(s.beaconRunning,false);assert.match(s.beaconLabel,/关灯/);
});
test('running beacon status is ignored when beacon connection is stale', () => {
  const s=project({beacon:{connected:false,status:{running:true}}});assert.equal(s.beaconRunning,false);assert.match(s.beaconLabel,/未连接/);
});
test('replay remains visibly historical even with a stale robot connection', () => {
  const s=project({source:'replay',link:{connected:true}});assert.equal(s.robot,false);assert.match(s.localLabel,/非现场/);assert.match(s.robotLabel,/非现场/);
});
test('losing the local service masks cached device and recording flags', () => {
  const s=project({source:'live',link:{connected:true},beacon:{connected:true,status:{running:true}},recording:{active:true,count:123}},false);
  assert.equal(s.robot,false);assert.equal(s.beacon,false);assert.equal(s.beaconRunning,false);assert.equal(s.recording,false);assert.match(s.robotLabel,/不可用/);assert.match(s.localLabel,/已断开/);
});
test('both connected endpoints can be displayed without implying beacon output', () => {
  const s=project({source:'live',link:{connected:true},beacon:{connected:true,status:{running:false}}});assert.equal(s.robot,true);assert.equal(s.beacon,true);assert.equal(s.beaconRunning,false);assert.match(s.caption,/均已连接/);
});

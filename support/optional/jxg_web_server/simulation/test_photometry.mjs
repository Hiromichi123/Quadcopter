import {test} from 'node:test';
import assert from 'node:assert/strict';
import {adaptEV, atmosphere, responseDefaults, sample} from '../web/brain/js/gazebo-photometry.js';

const standard={...responseDefaults, clouds:46, sky:1.14, temperature:5100};

test('old profile has a static sky',()=>{
  assert.deepEqual(atmosphere(standard,0),atmosphere(standard,10800));
  assert.equal(atmosphere(standard,0).cover,.46);
});

test('clouds are continuous and repeatable at the same simulation time',()=>{
  const profile={...standard,weather:95,period:12};
  assert.notEqual(sample(2027,42),sample(2028,42));
  assert.notEqual(atmosphere(profile,0).cover,atmosphere(profile,12).cover);
  assert.notDeepEqual(atmosphere(profile,3),atmosphere({...profile,seed:14},3));
  for (const t of [0,12,24,10800]) {
    const state=atmosphere(profile,t);
    assert.deepEqual(atmosphere(profile,t),state);
    assert.ok(Math.abs(state.cover-atmosphere(profile,t+1e-5).cover)<1e-6);
    assert.ok(state.cover>=0 && state.cover<=1 && state.sky>=0);
  }
});

test('exposure holds when paused, resets on rewind and respects limits',()=>{
  assert.equal(adaptEV(null,3,0,1.5),1.5);
  assert.equal(adaptEV(.5,-3,0,1.5),.5);
  assert.equal(adaptEV(.5,-3,-.1,1.5),-1.5);
  assert.equal(adaptEV(1,3,1.1,0),0);
});

test('exposure adapts faster to highlights and uses elapsed simulation time',()=>{
  const bright=adaptEV(0,-2,.25,3), dark=adaptEV(0,2,.25,3);
  assert.ok(Math.abs(bright)>dark);
  let ev=0;
  for(let i=0;i<5;i++) ev=adaptEV(ev,2,.05,3);
  assert.ok(Math.abs(ev-dark)<1e-9);
});

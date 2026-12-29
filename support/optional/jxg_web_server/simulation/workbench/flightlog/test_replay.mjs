import {test} from 'node:test';
import assert from 'node:assert/strict';
import {floorIndex, inferenceIndex, movieInferences} from '../../../web/js/replay-slice.js';

const at=(series,t)=>series[floorIndex(series,t)];
test('irregular camera frame spacing and repeated timestamps',()=>{
  const frames=[.02,.25,.25,3.8].map((t,id)=>({t,id}));
  assert.equal(at(frames,0),undefined);
  assert.equal(at(frames,.24).id,0);
  assert.equal(at(frames,.25).id,2);
  assert.equal(at(frames,3.79).id,2);
  assert.equal(at(frames,.1).id,0);
});
test('old simulated logs resolve targets only at the selection event',()=>{
  const timeline=inferenceIndex(['OBSERVE','TARGET_AMBIGUOUS','SELECT_TARGET'].map((code,i)=>({
    t:[4.3,4.85,5.25][i],topic:'agent',data:{code,candidates:[3,6],selected:i===2?6:null}
  })));
  assert.equal(at(timeline,4.2),undefined);
  assert.match(at(timeline,5.25).current.body,/选中 6/);
  assert.equal(at(timeline,4.85).current.active,true);
  assert.doesNotMatch(at(timeline,4.85).current.body,/选中/);
  assert.equal(at(timeline,4.85).completed,null);
});
test('request, decision, next request and last response stay aligned on reverse seek',()=>{
  const timeline=movieInferences([],[
    [500,'request',{role:'executor',prompt:'巡查'}],
    [1300,'decision',{tool:'observe'}],
    [2200,'receipt',{count:2}],
    [2300,'request',{role:'executor'}],
    [2400,'decision',{tool:'land'}]
  ]);
  assert.match(at(timeline,2.4).current.body,/land/);
  assert.match(at(timeline,2.31).current.body,/count/);
  assert.match(at(timeline,2.31).completed.body,/observe/);
  assert.equal(at(timeline,.5).current.prompt,'巡查');
  assert.equal(at(timeline,1.29).completed,null);
});
test('concurrent calls do not close each other',()=>{
  const timeline=inferenceIndex([
    {t:1,topic:'llm',data:{request_id:'a',status:'running',prompt:'A'}},
    {t:2,topic:'llm',data:{request_id:'b',status:'running',prompt:'B'}},
    {t:3,topic:'llm',data:{request_id:'b',answer:'answer B'}},
    {t:4,topic:'llm',data:{request_id:'a',answer:'answer A'}}
  ]);
  assert.equal(at(timeline,3).current.prompt,'A');
  assert.equal(at(timeline,3).completed.body,'answer B');
  assert.equal(at(timeline,4).current.body,'answer A');
});
test('manual capture supports both explicit start and duration-based reconstruction',()=>{
  for(const explicit of [false,true]){
    const timeline=movieInferences([
      {t:2,telemetry:explicit?{inference:{id:77,prompt:'识别'}}:{}},
      {t:4,analysis:{prompt:'识别',answer:'目标 6',seconds:2}}
    ]);
    assert.equal(at(timeline,1.99),undefined);
    assert.equal(at(timeline,2).current.active,true);
    assert.doesNotMatch(at(timeline,3.999).current.body,/目标 6/);
    assert.equal(at(timeline,4).current.body,'目标 6');
  }
});

test('the current model input summarizes observations without exposing a future decision',()=>{
  const timeline=movieInferences([],[
    [1000,'receipt',{cell:'A7B2',count:1,objects:[{offset_px:{right:104,up:209}}],image_sha256:'unrelated'}],
    [1000,'request',{role:'executor'}],
    [1500,'decision',{tool:'observe',skill:'east'}]
  ]);
  assert.match(at(timeline,1.49).current.body,/A7B2.*1 个目标.*右104 px，上209 px/);
  assert.doesNotMatch(at(timeline,1.49).current.body,/unrelated|east/);
  assert.match(at(timeline,1.5).current.body,/observe/);
});

import test from 'node:test';
import assert from 'node:assert/strict';
import { DynamicDrawUsage } from 'three';
import { LinkSelection,NEARBY_LIMIT,NEARBY_DEGREE,NEARBY_DISTANCE } from '../src/rendering/linkVisibility.ts';
import { SegmentBuffer } from '../src/rendering/SegmentBuffer.ts';
import type { Robot } from '../src/types.ts';

function robot(id:number,x:number,z:number):Robot{return {id,x,z,vx:0,vz:0,heading:0,radius:.32,speed:0};}
const robots=[robot(10,0,0),robot(20,1,0),robot(30,2,0),robot(40,9,0)];
const links:[number,number][]=[[0,1],[0,2],[1,2],[2,3]];

test('Off returns no edges and does not allocate a GPU buffer',()=>{
  const selector=new LinkSelection(),buffer=new SegmentBuffer();
  const count=selector.select('off',10,links,robots);buffer.ensure(count);buffer.commit(count);
  assert.equal(count,0);assert.equal(buffer.capacity,0);assert.equal(buffer.geometry.drawRange.count,0);buffer.dispose();
});
test('selected mode uses robot IDs, switches selection, and clears',()=>{
  const selector=new LinkSelection();
  assert.equal(selector.select('selected',null,links,robots),0);
  let count=selector.select('selected',10,links,robots);
  assert.deepEqual(Array.from(selector.indices.slice(0,count)),[0,1]);
  count=selector.select('selected',30,links,robots);
  assert.deepEqual(Array.from(selector.indices.slice(0,count)),[1,2,3]);
  assert.equal(selector.select('selected',999,links,robots),0);
});
test('All preserves every active edge and never invents links',()=>{
  const selector=new LinkSelection(),count=selector.select('all',null,links,robots);
  assert.equal(count,links.length);assert.deepEqual(Array.from(selector.indices.slice(0,count)),[0,1,2,3]);
});
test('Nearby selects short links, with stable ordering and a hard per-robot/global cap',()=>{
  const fleet=Array.from({length:80},(_,i)=>robot(i,(i%10)*.3,Math.floor(i/10)*.3));
  const edges:[number,number][]=[];
  for(let i=0;i<80;i++)for(let j=0;j<i;j++)edges.push([j,i]);
  const selector=new LinkSelection(),count=selector.select('nearby',null,edges,fleet),degree=new Uint8Array(80);
  assert.equal(count,NEARBY_LIMIT);
  const first=Array.from(selector.indices.slice(0,count));
  for(const index of first){const [a,b]=edges[index];degree[a]++;degree[b]++;assert.ok(Math.hypot(fleet[a].x-fleet[b].x,fleet[a].z-fleet[b].z)<=NEARBY_DISTANCE);}
  assert.ok(Array.from(degree).every(value=>value<=NEARBY_DEGREE));
  selector.select('nearby',null,edges,fleet);assert.deepEqual(Array.from(selector.indices.slice(0,count)),first);
});
test('Nearby excludes distant active links',()=>{
  const selector=new LinkSelection(),count=selector.select('nearby',null,links,robots);
  assert.equal(count,3);assert.ok(!Array.from(selector.indices.slice(0,count)).includes(3));
});
test('visual filtering does not mutate any robot or communication input',()=>{
  const before=JSON.stringify({robots,links}),selector=new LinkSelection();
  for(const mode of ['off','selected','nearby','all'] as const)selector.select(mode,20,links,robots);
  assert.equal(JSON.stringify({robots,links}),before);
});
test('invalid edges are ignored safely',()=>{
  const selector=new LinkSelection();
  assert.equal(selector.select('all',null,[[0,0],[0,999],[-1,2]],robots),0);
});
test('segment geometry and typed buffers are reused across updates and mode changes',()=>{
  const buffer=new SegmentBuffer();buffer.ensure(40);
  const geometry=buffer.geometry,array=buffer.positions,attribute=geometry.getAttribute('position');
  for(let i=0;i<100;i++){buffer.ensure(20);buffer.positions[0]=i;buffer.commit(20);}
  assert.equal(buffer.geometry,geometry);assert.equal(buffer.positions,array);assert.equal(geometry.getAttribute('position'),attribute);
  assert.equal(attribute.usage,DynamicDrawUsage);assert.equal(geometry.drawRange.count,40);
  buffer.commit(0);assert.equal(geometry.drawRange.count,0);buffer.ensure(40);assert.equal(buffer.positions,array);buffer.dispose();
});
test('buffer growth disposes the old GPU storage only when capacity is exceeded',()=>{
  const buffer=new SegmentBuffer();let disposed=0;buffer.geometry.addEventListener('dispose',()=>disposed++);
  buffer.ensure(1);const first=buffer.positions;buffer.ensure(16);assert.equal(buffer.positions,first);
  buffer.ensure(17);assert.notEqual(buffer.positions,first);assert.equal(disposed,1);assert.ok(buffer.capacity>=17);
  buffer.commit(17);assert.equal(buffer.geometry.drawRange.count,34);buffer.dispose();assert.equal(disposed,2);
});

import { useRef } from 'react';
import { useFrame, useThree } from '@react-three/fiber';

export type RenderResult={fps:number;p95FrameMs:number;renderCpuMs:number;averageDrawCalls:number;geometries:number;triangles:number;frames:number;durationSeconds:number;visibleLinks:number|null;viewport:string;dpr:number};

export function Probe({done}:{done:(result:RenderResult)=>void}) {
  const {gl,scene,camera,size}=useThree();
  const frameStart=useRef(0);
  const data=useRef({start:performance.now(),last:0,first:0,frames:[] as number[],calls:0,cpu:0,triangles:0,finished:false});
  useFrame(()=>{frameStart.current=performance.now();},-100);
  useFrame(()=>{
    gl.render(scene,camera);
    const sample=data.current,now=performance.now();
    if(sample.finished)return;
    if(now-sample.start<2000){sample.last=now;return;}
    if(!sample.first){sample.first=now;sample.last=now;return;}
    sample.frames.push(now-sample.last);sample.last=now;
    sample.cpu+=now-frameStart.current;
    sample.calls+=gl.info.render.calls;sample.triangles=Math.max(sample.triangles,gl.info.render.triangles);
    if(now-sample.first>=8000){
      sample.finished=true;
      const sorted=[...sample.frames].sort((a,b)=>a-b);
      const links=scene.getObjectByName('communication-links') as import('three').LineSegments|undefined;
      done({fps:sample.frames.length*1000/(now-sample.first),p95FrameMs:sorted[Math.floor(sorted.length*.95)],renderCpuMs:sample.cpu/sample.frames.length,
            averageDrawCalls:sample.calls/sample.frames.length,geometries:gl.info.memory.geometries,
            triangles:sample.triangles,frames:sample.frames.length,durationSeconds:(now-sample.first)/1000,
            visibleLinks:links?links.geometry.drawRange.count/2:null,viewport:`${size.width}x${size.height}`,dpr:gl.getPixelRatio()});
    }
  },1);
  return null;
}

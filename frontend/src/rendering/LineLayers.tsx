import { useEffect,useLayoutEffect,useMemo,useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import type { LineSegments } from 'three';
import type { State } from '../types';
import { SegmentBuffer } from './SegmentBuffer';
import { LinkSelection,type CommunicationMode } from './linkVisibility';

export function CommunicationLines({state,poses,mode,selected}:{state:State;poses:Float32Array;mode:CommunicationMode;selected:number|null}){
  const buffer=useMemo(()=>new SegmentBuffer(),[]),selection=useMemo(()=>new LinkSelection(),[]),count=useRef(0),dirty=useRef(true),mesh=useRef<LineSegments>(null);
  useEffect(()=>()=>buffer.dispose(),[buffer]);
  useLayoutEffect(()=>{
    count.current=selection.select(mode,selected,state.communication_links,state.robots);
    buffer.ensure(count.current);buffer.commit(count.current);dirty.current=true;
    if(mesh.current)mesh.current.visible=count.current>0;
  },[state.steps,state.revision,state.communication_links.length,state.running,mode,selected,buffer,selection]);
  useFrame(()=>{
    if(!count.current||(!state.running&&!dirty.current))return;
    dirty.current=false;
    const out=buffer.positions;
    for(let edge=0;edge<count.current;edge++){
      const [i,j]=state.communication_links[selection.indices[edge]];
      const offset=edge*6;
      out[offset]=poses[i*3];out[offset+1]=.55;out[offset+2]=poses[i*3+2];
      out[offset+3]=poses[j*3];out[offset+4]=.55;out[offset+5]=poses[j*3+2];
    }
    buffer.commit(count.current);
  },-1);
  return <lineSegments ref={mesh} visible={false} name="communication-links" frustumCulled={false} raycast={()=>{}} dispose={null}><primitive object={buffer.geometry} attach="geometry"/><lineBasicMaterial color="#86a9ff" transparent opacity={.45} depthWrite={false}/></lineSegments>;
}

export function PolylineLayer({state,kind,visible}:{state:State;kind:'paths'|'routes';visible:boolean}){
  const buffer=useMemo(()=>new SegmentBuffer(),[]),mesh=useRef<LineSegments>(null);
  useEffect(()=>()=>buffer.dispose(),[buffer]);
  const version=kind==='paths'?Math.floor(state.steps/6):state.steps;
  useLayoutEffect(()=>{
    if(!visible){buffer.commit(0);if(mesh.current)mesh.current.visible=false;return;}
    const lines=kind==='paths'?state.paths:state.mission?.routes??[];
    let segments=0;
    for(const line of lines)segments+=Math.max(0,line.length-(kind==='paths'?1:0));
    buffer.ensure(segments);
    const out=buffer.positions,w=state.config.width/2,d=state.config.depth/2,y=kind==='paths'?.045:.09;
    let offset=0;
    for(let i=0;i<lines.length;i++){
      const line=lines[i];
      let x=kind==='routes'?state.robots[i].x:line[0]?.[0],z=kind==='routes'?state.robots[i].z:line[0]?.[1];
      for(let j=kind==='routes'?0:1;j<line.length;j++){
        const p=line[j];
        out[offset++]=x-w;out[offset++]=y;out[offset++]=z-d;
        out[offset++]=p[0]-w;out[offset++]=y;out[offset++]=p[1]-d;x=p[0];z=p[1];
      }
    }
    buffer.commit(segments);
    if(mesh.current)mesh.current.visible=segments>0;
  },[version,state.revision,state.config.width,state.config.depth,state.robots.length,visible,buffer,kind]);
  return <lineSegments ref={mesh} visible={false} name={kind==='paths'?'trajectories':'planned-routes'} frustumCulled={false} raycast={()=>{}} dispose={null}><primitive object={buffer.geometry} attach="geometry"/><lineBasicMaterial color={kind==='paths'?'#53c9aa':'#75a7ff'} transparent opacity={kind==='paths'?.45:.75} depthWrite={false}/></lineSegments>;
}

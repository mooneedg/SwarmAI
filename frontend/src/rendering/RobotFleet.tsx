import { useEffect,useLayoutEffect,useMemo,useRef } from 'react';
import type { RefObject } from 'react';
import { useFrame,useThree,type ThreeEvent } from '@react-three/fiber';
import { BoxGeometry,Color,ConeGeometry,CylinderGeometry,DynamicDrawUsage,Euler,InstancedMesh,Matrix4,Mesh,MeshBasicMaterial,MeshStandardMaterial,Quaternion,RingGeometry,Sphere,Vector3 } from 'three';
import type { State } from '../types';

export function RobotFleet({state,poses,directions,sensors,comms,onSelect}:{state:State;poses:Float32Array;directions:boolean;sensors:boolean;comms:boolean;onSelect:(id:number)=>void}){
  const body=useRef<InstancedMesh>(null),roof=useRef<InstancedMesh>(null),lamp=useRef<InstancedMesh>(null),wheels=useRef<InstancedMesh>(null),shaft=useRef<InstancedMesh>(null),tip=useRef<InstancedMesh>(null),sensor=useRef<InstancedMesh>(null),radio=useRef<InstancedMesh>(null);
  const headings=useRef(new Float64Array(80)),last=useRef('');
  const scratch=useMemo(()=>({base:new Matrix4(),world:new Matrix4(),q:new Quaternion(),p:new Vector3(),scale:new Vector3(1,1,1),axis:new Vector3(0,1,0),axisX:new Vector3(1,0,0)}),[]);
  const assets=useMemo(()=>({
    body:new CylinderGeometry(.3,.34,.4,24),roof:new CylinderGeometry(.23,.28,.08,24),lamp:new BoxGeometry(.12,.07,.17),wheel:new CylinderGeometry(.18,.18,.12,16),shaft:new CylinderGeometry(.025,.025,.65,6),tip:new ConeGeometry(.12,.3,8),ring:new RingGeometry(.992,1,64),
    shell:new MeshStandardMaterial({color:'#c8dddc',metalness:.55,roughness:.3}),cap:new MeshStandardMaterial({color:'#173c3b',metalness:.6}),light:new MeshStandardMaterial({color:'#62f6c5',emissive:'#24bc8b',emissiveIntensity:1.5}),tire:new MeshStandardMaterial({color:'#171c22'}),arrow:new MeshBasicMaterial({color:'#82f0c3'}),sensing:new MeshBasicMaterial({color:'#5eeac0',transparent:true,opacity:.45,depthWrite:false}),communication:new MeshBasicMaterial({color:'#7194ec',transparent:true,opacity:.22,depthWrite:false}),
  }),[]);
  const locals=useMemo(()=>{
    function matrix(x:number,y:number,z:number,rx=0,rz=0){const m=new Matrix4();const q=new Quaternion();q.setFromEuler(new Euler(rx,0,rz));return m.compose(new Vector3(x,y,z),q,new Vector3(1,1,1));}
    return [matrix(0,.34,0),matrix(0,.56,0),matrix(.22,.62,0),matrix(0,.18,-.28,Math.PI/2),matrix(0,.18,.28,Math.PI/2),matrix(.65,.08,0,0,-Math.PI/2),matrix(1.05,.08,0,0,-Math.PI/2)];
  },[]);
  useEffect(()=>()=>Object.values(assets).forEach(asset=>asset.dispose()),[assets]);
  useEffect(()=>{
    const owned=[body.current,roof.current,lamp.current,wheels.current,shaft.current,tip.current,sensor.current,radio.current];
    return ()=>owned.forEach(mesh=>mesh?.dispose());
  },[state.robots.length]);
  useLayoutEffect(()=>{
    for(let i=0;i<state.robots.length;i++){
      poses[i*3]=state.robots[i].x-state.config.width/2;poses[i*3+1]=0;poses[i*3+2]=state.robots[i].z-state.config.depth/2;headings.current[i]=-state.robots[i].heading;
    }
    for(const ref of [body,roof,lamp,wheels,shaft,tip,sensor,radio])if(ref.current){ref.current.instanceMatrix.setUsage(DynamicDrawUsage);ref.current.boundingSphere=new Sphere(new Vector3(),Math.hypot(state.config.width,state.config.depth));}
    last.current='';
  },[state.revision,state.robots.length,state.config.width,state.config.depth,poses]);
  const enabledSignature=state.robots.map(r=>r.enabled===false?'0':'1').join('');
  useLayoutEffect(()=>{
    const color=new Color();
    for(let i=0;i<state.robots.length;i++)body.current?.setColorAt(i,color.set(state.robots[i].enabled===false?'#d65a62':'#ffffff'));
    if(body.current?.instanceColor)body.current.instanceColor.needsUpdate=true;
    assets.shell.needsUpdate=true;
  },[enabledSignature,state.robots.length,assets]);
  useFrame((_,delta)=>{
    const stamp=`${state.revision}:${state.steps}:${state.running}:${state.config.sensor_range}:${state.config.communication_range}`;
    if(!state.running&&last.current===stamp)return;
    last.current=stamp;
    const blend=state.running?1-Math.exp(-delta*24):1;
    const {base,world,q,p,scale,axis}=scratch;
    for(let i=0;i<state.robots.length;i++){
      const robot=state.robots[i],offset=i*3;
      poses[offset]+=(robot.x-state.config.width/2-poses[offset])*blend;
      poses[offset+2]+=(robot.z-state.config.depth/2-poses[offset+2])*blend;
      const turn=-robot.heading-headings.current[i];headings.current[i]+=Math.atan2(Math.sin(turn),Math.cos(turn))*blend;
      p.set(poses[offset],0,poses[offset+2]);q.setFromAxisAngle(axis,headings.current[i]);scale.set(1,1,1);base.compose(p,q,scale);
      body.current?.setMatrixAt(i,world.multiplyMatrices(base,locals[0]));roof.current?.setMatrixAt(i,world.multiplyMatrices(base,locals[1]));lamp.current?.setMatrixAt(i,world.multiplyMatrices(base,locals[2]));
      wheels.current?.setMatrixAt(i*2,world.multiplyMatrices(base,locals[3]));wheels.current?.setMatrixAt(i*2+1,world.multiplyMatrices(base,locals[4]));
      shaft.current?.setMatrixAt(i,world.multiplyMatrices(base,locals[5]));tip.current?.setMatrixAt(i,world.multiplyMatrices(base,locals[6]));
      q.setFromAxisAngle(scratch.axisX,-Math.PI/2);p.y=.025;scale.setScalar(state.config.sensor_range);sensor.current?.setMatrixAt(i,world.compose(p,q,scale));
      p.y=.02;scale.setScalar(state.config.communication_range);radio.current?.setMatrixAt(i,world.compose(p,q,scale));
    }
    for(const ref of [body,roof,lamp,wheels,shaft,tip,sensor,radio])if(ref.current)ref.current.instanceMatrix.needsUpdate=true;
  },-2);
  const count=state.robots.length;
  function select(event:ThreeEvent<MouseEvent>,wheel=false){if(event.instanceId===undefined||event.delta>4)return;event.stopPropagation();onSelect(state.robots[Math.floor(event.instanceId/(wheel?2:1))].id);}
  return <group dispose={null}>
    <instancedMesh ref={body} args={[assets.body,assets.shell,count]} frustumCulled={false} castShadow onClick={e=>select(e)}/>
    <instancedMesh ref={roof} args={[assets.roof,assets.cap,count]} frustumCulled={false} onClick={e=>select(e)}/>
    <instancedMesh ref={lamp} args={[assets.lamp,assets.light,count]} frustumCulled={false} onClick={e=>select(e)}/>
    <instancedMesh ref={wheels} args={[assets.wheel,assets.tire,count*2]} frustumCulled={false} onClick={e=>select(e,true)}/>
    <instancedMesh ref={shaft} args={[assets.shaft,assets.arrow,count]} frustumCulled={false} visible={directions} onClick={directions?e=>select(e):undefined}/>
    <instancedMesh ref={tip} args={[assets.tip,assets.arrow,count]} frustumCulled={false} visible={directions} onClick={directions?e=>select(e):undefined}/>
    <instancedMesh ref={sensor} args={[assets.ring,assets.sensing,count]} frustumCulled={false} visible={sensors} raycast={()=>{}}/>
    <instancedMesh ref={radio} args={[assets.ring,assets.communication,count]} frustumCulled={false} visible={comms} raycast={()=>{}}/>
  </group>;
}

export function LabelProjection({state,poses,elements}:{state:State;poses:Float32Array;elements:RefObject<(HTMLButtonElement|null)[]>}){
  const point=useMemo(()=>new Vector3(),[]),last=useRef(0),matrix=useRef(new Float64Array(16));
  const {camera,size}=useThree();
  useFrame(()=>{
    const now=performance.now(),values=camera.matrixWorld.elements;
    let moved=false;for(let i=0;i<16;i++)if(matrix.current[i]!==values[i]){moved=true;break;}
    if(!moved&&now-last.current<100)return;
    last.current=now;matrix.current.set(values);
    for(let i=0;i<state.robots.length;i++){
      const element=elements.current[i];if(!element)continue;
      point.set(poses[i*3],.8,poses[i*3+2]).project(camera);
      element.style.display=point.z>1||point.z< -1||Math.abs(point.x)>1.1||Math.abs(point.y)>1.1?'none':'block';
      element.style.transform=`translate3d(${(point.x*.5+.5)*size.width}px,${(-point.y*.5+.5)*size.height-18}px,0) translate(-50%,-100%)`;
    }
  });
  return null;
}

export function RobotLabels({state,elements,onSelect,selected}:{state:State;elements:RefObject<(HTMLButtonElement|null)[]>;onSelect:(id:number)=>void;selected:number|null}){
  return <>{state.robots.map((robot,i)=><button key={robot.id} ref={el=>{elements.current[i]=el;}} className={`robot-label ${robot.enabled===false?'robot-disabled':''} ${selected===robot.id?'robot-selected':''}`} aria-label={`Select robot R${String(robot.id+1).padStart(2,'0')}`} onClick={event=>{event.stopPropagation();onSelect(robot.id);}}>R{String(robot.id+1).padStart(2,'0')}{robot.enabled===false?' · DISABLED':''}{state.mission?.assignments[i]!=null&&` / T${state.mission.assignments[i]!+1}`}</button>)}</>;
}

export function SelectionMarker({state,poses,selected}:{state:State;poses:Float32Array;selected:number|null}){
  const ref=useRef<Mesh>(null),index=state.robots.findIndex(r=>r.id===selected);
  useFrame(()=>{if(ref.current&&index>=0)ref.current.position.set(poses[index*3],.04,poses[index*3+2]);});
  return <mesh ref={ref} visible={index>=0} rotation={[-Math.PI/2,0,0]} raycast={()=>{}}><ringGeometry args={[.43,.48,32]}/><meshBasicMaterial color="#f0ce88" depthWrite={false}/></mesh>;
}

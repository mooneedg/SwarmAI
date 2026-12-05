import { useEffect, useRef, useMemo } from 'react';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { Grid, Html, OrbitControls, Line } from '@react-three/drei';
import { Vector3, Group } from 'three';
import type { Config, Robot, State } from '../types';
import { MissionScene } from './BaselineMissionScene';

function RobotModel({robot,config,ids,sensors,comms,running,directions,assignment}:{robot:Robot;config:Config;ids:boolean;sensors:boolean;comms:boolean;running:boolean;directions:boolean;assignment:number|null}) {
  const group = useRef<Group>(null);
  const body = useRef<Group>(null);
  const target = useRef(new Vector3());
  // Frame-time damping affects the view only. Python owns position and heading.
  useFrame((_,delta)=>{
    const blend=running?1-Math.exp(-delta*24):1;
    if(group.current){
      target.current.set(robot.x-config.width/2,0,robot.z-config.depth/2);
      group.current.position.lerp(target.current,blend);
    }
    if(body.current){
      const difference=-robot.heading-body.current.rotation.y;
      const shortestTurn=Math.atan2(Math.sin(difference),Math.cos(difference));
      body.current.rotation.y+=shortestTurn*blend;
    }
  });
  return <group ref={group}>
    <group ref={body}>
      <mesh position={[0,.34,0]} castShadow><cylinderGeometry args={[.3,.34,.4,24]}/><meshStandardMaterial color="#c8dddc" metalness={.55} roughness={.3}/></mesh>
      <mesh position={[0,.56,0]}><cylinderGeometry args={[.23,.28,.08,24]}/><meshStandardMaterial color="#173c3b" metalness={.6}/></mesh>
      <mesh position={[.22,.62,0]}><boxGeometry args={[.12,.07,.17]}/><meshStandardMaterial color="#62f6c5" emissive="#24bc8b" emissiveIntensity={1.5}/></mesh>
      {[-.28,.28].map(z=><mesh key={z} position={[0,.18,z]} rotation={[Math.PI/2,0,0]}><cylinderGeometry args={[.18,.18,.12,16]}/><meshStandardMaterial color="#171c22"/></mesh>)}
      {directions&&<group><mesh position={[.65,.08,0]} rotation={[0,0,-Math.PI/2]}><cylinderGeometry args={[.025,.025,.65,6]}/><meshBasicMaterial color="#82f0c3"/></mesh><mesh position={[1.05,.08,0]} rotation={[0,0,-Math.PI/2]}><coneGeometry args={[.12,.3,8]}/><meshBasicMaterial color="#82f0c3"/></mesh></group>}
    </group>
    {ids&&<Html position={[0,.8,0]} center><span className="robot-label" style={{display:'block',transform:'translateY(-18px)'}}>R{String(robot.id+1).padStart(2,'0')}{assignment!==null&&` / T${assignment+1}`}</span></Html>}
    {sensors&&<mesh rotation={[-Math.PI/2,0,0]} position={[0,.025,0]}><ringGeometry args={[config.sensor_range-.025,config.sensor_range,64]}/><meshBasicMaterial color="#5eeac0" transparent opacity={.45}/></mesh>}
    {comms&&<mesh rotation={[-Math.PI/2,0,0]} position={[0,.02,0]}><ringGeometry args={[config.communication_range-.02,config.communication_range,64]}/><meshBasicMaterial color="#7194ec" transparent opacity={.22}/></mesh>}
  </group>;
}

function Camera({top,reset,width,depth}:{top:boolean;reset:number;width:number;depth:number}) {
  const {camera,size} = useThree();
  useEffect(()=>{
    const direction=new Vector3(top?0:.55,top?1:.65,top?.0001:.72).normalize();
    let distance=Math.max(width,depth)*.7;
    for(let attempt=0;attempt<80;attempt++){
      camera.position.copy(direction).multiplyScalar(distance);camera.lookAt(0,0,0);camera.updateMatrixWorld();
      const corners=[[-width/2,-depth/2],[width/2,-depth/2],[-width/2,depth/2],[width/2,depth/2]];
      if(corners.every(([x,z])=>{const p=new Vector3(x,1,z).project(camera);return Math.abs(p.x)<.86&&Math.abs(p.y)<.82;}))break;
      distance*=1.05;
    }
  },[top,reset,camera,width,depth,size.width,size.height]);
  return <OrbitControls makeDefault target={[0,0,0]} minDistance={8} maxDistance={200} maxPolarAngle={Math.PI/2-.04}/>;
}

export function BaselineScene({state,s,ids,sensors,comms,top,cameraReset,links,paths,directions,routes,objectives,children}:{state:State|null;s:Config;ids:boolean;sensors:boolean;comms:boolean;top:boolean;cameraReset:number;links:boolean;paths:boolean;directions:boolean;routes:boolean;objectives:boolean;children?:import('react').ReactNode}) {
  const linkPoints=useMemo(()=>new Float32Array((state?.communication_links??[]).flatMap(([i,j])=>{const a=state!.robots[i],b=state!.robots[j];return [a.x-s.width/2,.55,a.z-s.depth/2,b.x-s.width/2,.55,b.z-s.depth/2];})),[state,s.width,s.depth]);
  return (<Canvas shadows camera={{position:[25,29,30],fov:45}} dpr={[1,1.5]}><color attach="background" args={['#11191f']}/><ambientLight intensity={1.2}/><directionalLight position={[12,25,8]} intensity={2.2} castShadow shadow-mapSize={[2048,2048]}/>
              <Camera top={top} reset={cameraReset} width={s.width} depth={s.depth}/>
              <mesh rotation={[-Math.PI/2,0,0]} receiveShadow><planeGeometry args={[s.width,s.depth]}/><meshStandardMaterial color="#202c33" roughness={.95}/></mesh>
              <Grid args={[s.width,s.depth]} position={[0,.01,0]} cellSize={1} cellThickness={.5} cellColor="#33444d" sectionSize={5} sectionColor="#47605e" sectionThickness={.8} fadeDistance={100}/>
              {[[-s.width/2,0],[s.width/2,0]].map(([x,z])=><mesh key={x} position={[x,.14,z]}><boxGeometry args={[.1,.28,s.depth]}/><meshStandardMaterial color="#6c8c89"/></mesh>)}
              {[-s.depth/2,s.depth/2].map(z=><mesh key={z} position={[0,.14,z]}><boxGeometry args={[s.width,.28,.1]}/><meshStandardMaterial color="#6c8c89"/></mesh>)}
              {state?.obstacles.map((o,i)=><group key={i} position={[o.x+o.width/2-s.width/2,.6,o.z+o.depth/2-s.depth/2]}><mesh castShadow receiveShadow><boxGeometry args={[o.width,1.2,o.depth]}/><meshStandardMaterial color="#53616a" metalness={.2} roughness={.65}/></mesh></group>)}
              {links&&linkPoints.length>0&&<lineSegments><bufferGeometry><bufferAttribute attach="attributes-position" args={[linkPoints,3]}/></bufferGeometry><lineBasicMaterial color="#86a9ff" transparent opacity={.45}/></lineSegments>}
              {paths&&state?.paths.map((path,i)=>path.length>1&&<Line key={`${state.revision}-${i}`} points={path.map(([x,z])=>[x-s.width/2,.045,z-s.depth/2] as [number,number,number])} color="#53c9aa" transparent opacity={.45} lineWidth={1}/>)}
              {state&&<MissionScene state={state} config={s} routes={routes} objectives={objectives}/>}
              {state?.robots.map(r=><RobotModel key={`${state.revision}-${r.id}`} robot={r} config={s} ids={ids} sensors={sensors} comms={comms} running={state.running} directions={directions} assignment={state.mission?.assignments[r.id]??null}/>)}
            {children}</Canvas>);
}

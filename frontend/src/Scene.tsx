import { useMemo,useRef,type ReactNode } from 'react';
import { Canvas } from '@react-three/fiber';
import { Grid,OrbitControls } from '@react-three/drei';
import { Vector3 } from 'three';
import { useEffect } from 'react';
import { useThree } from '@react-three/fiber';
import type { Config,State } from './types';
import type { CommunicationMode } from './rendering/linkVisibility';
import { CommunicationLines,PolylineLayer } from './rendering/LineLayers';
import { RobotFleet,RobotLabels,LabelProjection,SelectionMarker } from './rendering/RobotFleet';
import { ExplorationLayer } from './ExplorationLayer';
import { MissionScene } from './MissionScene';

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


export type SceneProps={state:State|null;s:Config;ids:boolean;sensors:boolean;comms:boolean;top:boolean;cameraReset:number;communicationMode:CommunicationMode;selectedRobot:number|null;onSelectRobot:(id:number|null)=>void;paths:boolean;directions:boolean;routes:boolean;objectives:boolean;exploration?:boolean;active?:boolean;children?:ReactNode};

export function Scene({state,s,ids,sensors,comms,top,cameraReset,communicationMode,selectedRobot,onSelectRobot,paths,directions,routes,objectives,exploration=true,active=true,children}:SceneProps){
  const poses=useMemo(()=>new Float32Array(80*3),[]);
  const labelElements=useRef<(HTMLButtonElement|null)[]>([]);
  return <div className="scene-root"><Canvas shadows camera={{position:[25,29,30],fov:45}} dpr={[1,1.5]} frameloop={active?'always':'never'} onPointerMissed={event=>{if(event.type==='click'&&event.button===0&&event.target instanceof HTMLCanvasElement)onSelectRobot(null);}}>
    <color attach="background" args={['#11191f']}/><ambientLight intensity={1.2}/><directionalLight position={[12,25,8]} intensity={2.2} castShadow shadow-mapSize={[2048,2048]}/>
    <Camera top={top} reset={cameraReset} width={s.width} depth={s.depth}/>
    <mesh rotation={[-Math.PI/2,0,0]} receiveShadow onClick={event=>{if(event.delta>4)return;event.stopPropagation();onSelectRobot(null);}}><planeGeometry args={[s.width,s.depth]}/><meshStandardMaterial color="#202c33" roughness={.95}/></mesh>
    <Grid args={[s.width,s.depth]} position={[0,.01,0]} cellSize={1} cellThickness={.5} cellColor="#33444d" sectionSize={5} sectionColor="#47605e" sectionThickness={.8} fadeDistance={100}/>
    {[[-s.width/2,0],[s.width/2,0]].map(([x,z])=><mesh key={x} position={[x,.14,z]} onClick={event=>{event.stopPropagation();onSelectRobot(null);}}><boxGeometry args={[.1,.28,s.depth]}/><meshStandardMaterial color="#6c8c89"/></mesh>)}
    {[-s.depth/2,s.depth/2].map(z=><mesh key={z} position={[0,.14,z]} onClick={event=>{event.stopPropagation();onSelectRobot(null);}}><boxGeometry args={[s.width,.28,.1]}/><meshStandardMaterial color="#6c8c89"/></mesh>)}
    {state?.obstacles.map((o,i)=><mesh key={i} position={[o.x+o.width/2-s.width/2,.6,o.z+o.depth/2-s.depth/2]} rotation={[0,-(o.rotation??0)*Math.PI/180,0]} castShadow receiveShadow onClick={event=>{event.stopPropagation();onSelectRobot(null);}}><boxGeometry args={[o.width,1.2,o.depth]}/><meshStandardMaterial color={o.dynamic_id===undefined?'#53616a':'#c7984f'} metalness={.2} roughness={.65}/></mesh>)}
    {state&&<>
      <RobotFleet state={state} poses={poses} directions={directions} sensors={sensors} comms={comms} onSelect={onSelectRobot}/>
      <CommunicationLines state={state} poses={poses} mode={communicationMode} selected={selectedRobot}/>
      <PolylineLayer state={state} kind="paths" visible={paths}/>
      <PolylineLayer state={state} kind="routes" visible={routes}/>
      {exploration&&(state.mission?.type==='exploration'||state.mission?.type==='search_rescue')&&<ExplorationLayer state={state}/>}
      <MissionScene state={state} config={s} objectives={objectives}/>
      <SelectionMarker state={state} poses={poses} selected={selectedRobot}/>
      {ids&&<LabelProjection state={state} poses={poses} elements={labelElements}/>}
    </>}
    {children}
  </Canvas><div className="robot-label-layer">{ids&&state&&<RobotLabels state={state} elements={labelElements} onSelect={onSelectRobot} selected={selectedRobot}/>}</div></div>;
}

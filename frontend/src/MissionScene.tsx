import { Html } from '@react-three/drei';
import type { Config, State } from './types';

export function MissionScene({state,config,objectives}:{state:State;config:Config;objectives:boolean}) {
  const mission=state.mission;
  if(!mission)return null;
  const offset=(p:[number,number],y:number):[number,number,number]=>[p[0]-config.width/2,y,p[1]-config.depth/2];
  return <group>
    {objectives&&<>
      {(mission.type==='warehouse'||mission.type==='resource'||mission.type==='search_rescue')&&<group position={offset(mission.base,.04)}><mesh rotation={[-Math.PI/2,0,0]}><ringGeometry args={[.7,1,48]}/><meshBasicMaterial color="#6da8f6" transparent opacity={.7}/></mesh><Html style={{pointerEvents:'none'}} position={[0,.6,0]} center><span className="objective-label">{mission.type==='resource'?'BASE':mission.type==='search_rescue'?'RESCUE BASE':'DELIVERY'}</span></Html></group>}
      {mission.tasks.map(task=><group key={task.id}>
        {task.pickup&&task.status!=='active'&&task.status!=='completed'&&<group position={offset(task.pickup,.25)}><mesh castShadow>{mission.type==='resource'?<icosahedronGeometry args={[.28,0]}/>:<boxGeometry args={[.45,.45,.45]}/>}<meshStandardMaterial color={mission.type==='resource'?'#c5a2ef':mission.type==='search_rescue'?'#ee9298':'#e5b368'} metalness={.2}/></mesh><Html style={{pointerEvents:'none'}} position={[0,.7,0]} center><span className="objective-label">T{task.id+1}</span></Html></group>}
        {(!task.pickup)&&<group position={offset(task.destination,.055)}><mesh rotation={[-Math.PI/2,0,0]}><ringGeometry args={[.25,.38,24]}/><meshBasicMaterial color={task.status==='completed'?'#63e7ae':task.owner===null?'#b4a4da':'#e7b76e'}/></mesh><Html style={{pointerEvents:'none'}} position={[0,.3,0]} center><span className="objective-label">G{task.id+1}</span></Html></group>}
        {task.pickup&&task.status==='active'&&task.owner!==null&&<mesh position={[state.robots[task.owner].x-config.width/2,.95,state.robots[task.owner].z-config.depth/2]}><boxGeometry args={[.28,.28,.28]}/><meshStandardMaterial color={mission.type==='resource'?'#c5a2ef':mission.type==='search_rescue'?'#ee9298':'#e5b368'}/></mesh>}
      </group>)}
    </>}
  </group>;
}

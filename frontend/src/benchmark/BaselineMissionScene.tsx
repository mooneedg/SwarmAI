import { Html, Line } from '@react-three/drei';
import type { Config, State } from '../types';

export function MissionScene({state,config,routes,objectives}:{state:State;config:Config;routes:boolean;objectives:boolean}) {
  const mission=state.mission;
  if(!mission)return null;
  const offset=(p:[number,number],y:number):[number,number,number]=>[p[0]-config.width/2,y,p[1]-config.depth/2];
  return <group>
    {routes&&mission.routes.map((path,i)=>path.length>0&&<Line key={i} points={[[state.robots[i].x-config.width/2,.09,state.robots[i].z-config.depth/2],...path.map(p=>offset(p,.09))]} color="#75a7ff" lineWidth={1.6} transparent opacity={.75}/>)}
    {objectives&&<>
      {(mission.type==='warehouse'||mission.type==='resource')&&<group position={offset(mission.base,.04)}><mesh rotation={[-Math.PI/2,0,0]}><ringGeometry args={[.7,1,48]}/><meshBasicMaterial color="#6da8f6" transparent opacity={.7}/></mesh><Html position={[0,.6,0]} center><span className="objective-label">{mission.type==='resource'?'BASE':'DELIVERY'}</span></Html></group>}
      {mission.tasks.map(task=><group key={task.id}>
        {task.pickup&&task.status!=='active'&&task.status!=='completed'&&<group position={offset(task.pickup,.25)}><mesh castShadow>{mission.type==='resource'?<icosahedronGeometry args={[.28,0]}/>:<boxGeometry args={[.45,.45,.45]}/>}<meshStandardMaterial color={mission.type==='resource'?'#c5a2ef':'#e5b368'} metalness={.2}/></mesh><Html position={[0,.7,0]} center><span className="objective-label">T{task.id+1}</span></Html></group>}
        {(!task.pickup)&&<group position={offset(task.destination,.055)}><mesh rotation={[-Math.PI/2,0,0]}><ringGeometry args={[.25,.38,24]}/><meshBasicMaterial color={task.status==='completed'?'#63e7ae':task.owner===null?'#b4a4da':'#e7b76e'}/></mesh><Html position={[0,.3,0]} center><span className="objective-label">G{task.id+1}</span></Html></group>}
        {task.pickup&&task.status==='active'&&task.owner!==null&&<mesh position={[state.robots[task.owner].x-config.width/2,.95,state.robots[task.owner].z-config.depth/2]}><boxGeometry args={[.28,.28,.28]}/><meshStandardMaterial color={mission.type==='resource'?'#c5a2ef':'#e5b368'}/></mesh>}
      </group>)}
    </>}
  </group>;
}

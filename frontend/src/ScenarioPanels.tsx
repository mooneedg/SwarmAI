import { useEffect,useState } from 'react';
import { ShieldAlert,Compass } from 'lucide-react';
import type { Config,State } from './types';

export function ScenarioControls({state,config,change,connected,send}:{state:State|null;config:Config;change:(value:Config)=>void;connected:boolean;send:(command:string,extra?:object)=>void}){
  const [robot,setRobot]=useState(0);
  useEffect(()=>setRobot(0),[state?.config.robot_count]);
  const chosen=state?.robots[robot];
  function numeric(key:'dynamic_count'|'dynamic_speed'|'dynamic_amplitude'|'failure_after'|'packet_loss'|'blackout_period'|'blackout_duration',label:string,min:number,max:number,step=1){return <label>{label}<input aria-label={label} type="number" min={min} max={max} step={step} value={config[key]} onChange={e=>change({...config,[key]:+e.target.value})}/></label>;}
  return <section className="settings-card"><div className="panel-bar"><div><ShieldAlert size={17}/><strong>Scenarios and recovery</strong></div></div><div className="settings-body scenario-controls">
    <h3>Robot failures</h3><label>Robot<select aria-label="Failure robot" value={robot} onChange={e=>setRobot(+e.target.value)}>{state?.robots.map(r=><option key={r.id} value={r.id}>R{String(r.id+1).padStart(2,'0')} · {r.enabled===false?'disabled':'operational'}</option>)}</select></label>
    <div className="training-buttons"><button disabled={!connected||!chosen||chosen.enabled===false} onClick={()=>send('robot',{robot,enabled:false})}>Disable robot</button><button disabled={!connected||!chosen||chosen.enabled!==false} onClick={()=>send('robot',{robot,enabled:true})}>Repair robot</button></div><small>Disabled robots remain solid. Unfinished tasks return to local auctions. Repair restores the robot at its current position.</small>
    {numeric('failure_after','Scheduled failure after (s)',0,3600,.5)}<label>Scheduled robot (ID)<input aria-label="Scheduled robot ID" type="number" min="1" max={config.robot_count} value={config.failure_robot+1} onChange={e=>change({...config,failure_robot:+e.target.value-1})}/></label><small>Zero seconds disables scheduling. Schedule uses simulation time after reset.</small>
    <h3>Moving obstacles</h3>{numeric('dynamic_count','Moving obstacle count',0,8)}<label>Movement pattern<select aria-label="Obstacle movement pattern" value={config.dynamic_pattern} onChange={e=>change({...config,dynamic_pattern:e.target.value as Config['dynamic_pattern']})}><option value="linear_x">X-axis patrol</option><option value="linear_z">Z-axis patrol</option><option value="circle">Circular patrol</option></select></label><div className="field-pair">{numeric('dynamic_speed','Obstacle speed (m/s)',.05,.8,.05)}{numeric('dynamic_amplitude','Patrol extent (m)',.25,3,.25)}</div>
    <button className="apply" disabled={!connected} onClick={()=>send('reset',{config})}>Apply scenario & reset</button><small>Moving obstacles and the failure schedule require reset. Obstacle motion stops or reverses at contact.</small>
    <h3>Communication disruptions</h3>{numeric('packet_loss','Packet loss (0–1)',0,1,.05)}<div className="field-pair">{numeric('blackout_period','Blackout period (s)',0,600,.5)}{numeric('blackout_duration','Blackout duration (s)',0,600,.5)}</div><button className="apply" disabled={!connected} onClick={()=>send('disruption',{config:{packet_loss:config.packet_loss,blackout_period:config.blackout_period,blackout_duration:config.blackout_duration}})}>Apply radio disruption</button><small>Applies during a mission. Packet loss and blackout affect state packets, task offers/bids/grants, and shared discoveries. Zero timing disables periodic blackout.</small>
  </div></section>;
}

export function ScenarioMetrics({state}:{state:State|null}){
  const scenario=state?.scenario,m=state?.mission;
  return <section className="telemetry"><div className="panel-bar"><div><Compass size={17}/><strong>Discovery and recovery</strong></div><span className="subtle">Simulation events</span></div><div className="swarm-metrics">
    <div><span>Surveyed reachable area</span><strong>{m?.exploration_coverage===undefined?'—':`${(m.exploration_coverage*100).toFixed(1)}%`}</strong><p>Union of actual sensor and shared map records</p></div>
    <div><span>Discovered rescue targets</span><strong>{m?.type==='search_rescue'?`${m.discovered_targets??0} / ${m.target_count??0}`:'—'}</strong><p>Hidden targets appear after sensor detection</p></div>
    <div><span>Mean task reassignment time</span><strong>{m?.recovery_time==null?'—':`${m.recovery_time.toFixed(2)} s`}</strong><p>{m?.pending_recoveries??0} recoveries await a new owner</p></div>
    <div><span>Disabled robots</span><strong>{scenario?.disabled_robots??0}</strong><p>{scenario?.moving_obstacles??0} moving obstacles</p></div>
    <div><span>Dropped messages</span><strong>{scenario?.dropped_messages.toLocaleString()??'—'}</strong><p>Radio {scenario?.radio_blackout?'BLACKOUT':'available'} · state and mission protocols</p></div>
    <div><span>Discovery map deliveries</span><strong>{m?.map_shares?.toLocaleString()??0}</strong><p>{m?.shared_cells??0} newly learned cells at receivers</p></div>
  </div>{!!scenario?.events.length&&<div className="mission-events">{scenario.events.slice(-4).map((e,i)=><span key={i}>{e.time.toFixed(1)} s · R{e.robot+1} · {e.event}</span>)}</div>}</section>;
}

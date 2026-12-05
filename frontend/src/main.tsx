import React, { useEffect, useRef, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { Scene } from './Scene';
import type { CommunicationMode } from './rendering/linkVisibility';
import { SwarmControls, SwarmMetrics } from './SwarmPanels';
import { MissionControls, MissionProgress } from './MissionPanels';
import { ScenarioControls,ScenarioMetrics } from './ScenarioPanels';
import { ExperimentPanel } from './ExperimentPanel';
import { TrainingWorkspace } from './TrainingWorkspace';
import { EnvironmentEditor } from './EnvironmentEditor';
import { ScenarioPicker } from './ScenarioPicker';
import { RobotInspector } from './RobotInspector';
import type { Config, State } from './types';
import { Activity, Box, ChevronDown, CircleHelp, Crosshair, Maximize, Pause, Play, Radio, RotateCcw, Settings2, Shield, Wifi, Zap } from 'lucide-react';
import './style.css';

const initial:Config = {robot_count:16,seed:42,width:30,depth:24,layout:'blocks',sensor_range:2,communication_range:4,mode:'independent',separation_weight:1.5,alignment_weight:1,cohesion_weight:.5,mission:'none',task_count:8,obstacle_count:8,formation:'line',formation_spacing:1.4,objective_x:null,objective_z:null,dynamic_count:0,dynamic_pattern:'linear_x',dynamic_speed:.4,dynamic_amplitude:1.5,failure_after:0,failure_robot:0,packet_loss:0,blackout_period:0,blackout_duration:0,coverage_goal:.9};

function App(){
  const [view,setView]=useState<'simulation'|'training'|'experiments'|'results'|'settings'>('simulation');
  const [savedVersion,setSavedVersion]=useState(0);
  const [state,setState]=useState<State|null>(null), [config,setConfig]=useState(initial), [connected,setConnected]=useState(false), [error,setError]=useState('');
  const [ids,setIds]=useState(true),[sensors,setSensors]=useState(false),[comms,setComms]=useState(false),[top,setTop]=useState(false),[cameraReset,setCameraReset]=useState(0);
  const [communicationMode,setCommunicationMode]=useState<CommunicationMode>('off'),[selectedRobot,setSelectedRobot]=useState<number|null>(null);
  const [paths,setPaths]=useState(true),[directions,setDirections]=useState(true);
  const [exploration,setExploration]=useState(true);
  const [routes,setRoutes]=useState(true),[objectives,setObjectives]=useState(true);
  useEffect(()=>setSelectedRobot(null),[state?.revision,state?.config.robot_count]);
  const [history,setHistory]=useState<{t:number;v:number}[]>([]);
  const ws=useRef<WebSocket|null>(null), last=useRef<{t:number;d:number}|null>(null), revision=useRef<number|null>(null), appliedConfig=useRef('');
  useEffect(()=>{
    let closed=false, timer:ReturnType<typeof setTimeout>;
    function connect(){
      const socket=new WebSocket(`${location.protocol==='https:'?'wss':'ws'}://${location.host}/ws`);ws.current=socket;
      socket.onopen=()=>{setConnected(true);setError('');};
      socket.onmessage=e=>{const data=JSON.parse(e.data);if(data.type==='error'){setError(data.message);return;}setState(data);
        const signature=JSON.stringify(data.config);if(appliedConfig.current!==signature){appliedConfig.current=signature;setConfig(data.config);}
        if(revision.current!==data.revision){revision.current=data.revision;setConfig(data.config);last.current=null;setHistory([]);}
        if(!last.current||data.time<last.current.t){last.current={t:data.time,d:data.distance};setHistory([]);}
        else if(data.time-last.current.t>=.5){const v=(data.distance-last.current.d)/(data.time-last.current.t);last.current={t:data.time,d:data.distance};setHistory(h=>[...h.filter(p=>data.time-p.t<=30),{t:data.time,v}]);}
      };
      socket.onclose=()=>{setConnected(false);if(!closed)timer=setTimeout(connect,1500);};
    }
    connect();return()=>{closed=true;clearTimeout(timer);ws.current?.close();};
  },[]);
  function send(command:string,extra:object={}){if(ws.current?.readyState===WebSocket.OPEN){setError('');ws.current.send(JSON.stringify({command,...extra}));}}
  const collisions=state?Object.values(state.collisions).reduce((a,b)=>a+b,0):0;
  const s=state?.config??config;
  const points=history.map((p,i)=>`${i*300/59},${65-Math.min(60,p.v/Math.max(1,s.robot_count*1.2)*60)}`).join(' ');
  const changed=JSON.stringify(config)!==JSON.stringify(s);
  return <div className="app-shell antialiased">
    <aside className="rail"><div className="brand-mark"><Box size={25}/></div><button className="rail-active" title="Simulation"><Box/></button><div className="rail-icon" title="Live metrics"><Activity/></div><div className="rail-icon" title="Local swarm intelligence"><Shield/></div><span className="rail-bottom"><CircleHelp size={20}/></span></aside>
    <main>
      <header><div className="wordmark">Swarm<span>AI</span><span className="divider"/><span className="workspace">Simulation Lab</span></div><div className="header-meta"><span className="phase">PHASE 07</span><span className="local"><i/>Local environment</span></div></header>
      <section className="page-heading"><div><div className="eyebrow">AUTONOMOUS ROBOTICS / SIMULATION</div><h1>Swarm workspace<span className="version">v0.7</span></h1><p>Dynamic worlds. Local discoveries. Measured recovery.</p></div><div className={`connection ${connected?'':'offline'}`}><Wifi size={15}/>{connected?'Engine connected':'Connecting to engine'}</div></section>
      <nav className="workspace-nav" aria-label="Workspace sections">{(['simulation','training','experiments','results','settings'] as const).map(item=><button key={item} className={view===item?'active':''} aria-current={view===item?'page':undefined} onClick={()=>setView(item)} title={`Open ${item==='settings'?'World Builder':item} workspace`}>{item==='settings'?'World Builder':item}</button>)}</nav>
      {error&&<div role="alert" className="global-error">{error}</div>}<div className={`content-grid view-${view}`}><section className="visual-column">
        <div hidden={view!=='simulation'}>
        <ScenarioPicker connected={connected} savedVersion={savedVersion} activeConfig={state?.config??null} revision={state?.revision} apply={next=>send('reset',{config:next})}/>
        <div className="metric-row">
          <Metric label="ACTIVE ROBOTS" value={state?.robots.length.toString()??'—'} unit="units" icon={<Box size={17}/>} detail={`${state?.scenario?.disabled_robots??0} disabled robots`}/>
          <Metric label="SIMULATION TIME" value={state?.time.toFixed(1)??'—'} unit="s" icon={<Activity size={17}/>} detail="Fixed step · 60 Hz"/>
          <Metric label="DISTANCE TRAVELED" value={state?.distance.toFixed(1)??'—'} unit="m" icon={<Zap size={17}/>} detail="Total ground distance"/>
          <Metric label="CONTACT EVENTS" value={collisions.toString()} unit="total" icon={<Shield size={17}/>} detail="Robots, obstacles & boundaries"/>
        </div>
        <section className="viewport-card"><div className="panel-bar"><div><span className="live-dot"/><strong>Environment view</strong><span className="subtle">3D / Ground plane</span></div><div className="view-tools"><button onClick={()=>setTop(!top)} className={top?'selected':''} title="Toggle top-down view"><Crosshair size={16}/>Top view</button><button onClick={()=>setCameraReset(v=>v+1)} title="Reset camera"><Maximize size={16}/></button></div></div>
          <div className="viewport">
            <Scene state={state} s={s} ids={ids} sensors={sensors} comms={comms} top={top} cameraReset={cameraReset} communicationMode={communicationMode} selectedRobot={selectedRobot} onSelectRobot={setSelectedRobot} paths={paths} directions={directions} routes={routes} objectives={objectives} exploration={exploration} active={view==='simulation'}/>
            <div className="scene-badge"><span className={state?.running?'live-dot':'paused-dot'}/>{state?.running?'SIMULATION RUNNING':'SIMULATION PAUSED'}</div>
            <div className="scene-scale">{s.width} × {s.depth} m<span>1 grid cell = 1 m</span></div>
            <div className="scene-legend"><i/>Robot<span className="obstacle-key"/>Static obstacle</div>
          </div>
          <div className="transport"><div className="transport-buttons"><button className="primary" disabled={!connected} onClick={()=>send(state?.running?'pause':'start')}>{state?.running?<Pause size={17}/>:<Play size={17}/>} {state?.running?'Pause':'Start simulation'}</button><button disabled={!connected} onClick={()=>send('reset')} title="Reset current environment"><RotateCcw size={17}/>Reset</button></div><label className="speed-label">Playback <select aria-label="Simulation speed" value={state?.speed??1} onChange={e=>send('speed',{value:Number(e.target.value)})}>{[.25,.5,1,2,4].map(v=><option key={v} value={v}>{v}×</option>)}</select></label></div>
        </section>
        <section className="telemetry"><div className="panel-bar"><div><Activity size={17}/><strong>Live telemetry</strong><span className="subtle">Simulation measurements</span></div><span className="subtle">Last 30 simulated seconds</span></div><div className="telemetry-body"><div className="chart-block"><div className="chart-label">Fleet movement rate <span>{history.at(-1)?.v.toFixed(2)??'0.00'} m/s</span></div><svg viewBox="0 0 300 80" role="img" aria-label="Fleet movement rate over simulation time"><path d="M0 15H300 M0 40H300 M0 65H300" stroke="#29353c" fill="none"/><polyline points={points} stroke="#63e2b6" strokeWidth="2" fill="none"/>{history.map((p,i)=><circle key={i} cx={i*300/59} cy={65-Math.min(60,p.v/Math.max(1,s.robot_count*1.2)*60)} r="3" fill="transparent"><title>{p.t.toFixed(1)} s: {p.v.toFixed(2)} m/s</title></circle>)}</svg><div className="chart-foot">{history.length?'Hover over a sample for its value':'Start the simulation to collect samples'}</div></div><div className="contact-breakdown"><span className="eyebrow">CONTACT BREAKDOWN</span>{(['robot','obstacle','boundary'] as const).map(k=><div key={k}><span>{k==='robot'?'Robot ↔ robot':k==='obstacle'?'Robot ↔ obstacle':'Environment boundary'}</span><b>{state?.collisions[k]??0}</b></div>)}</div></div></section>
        <RobotInspector state={state} selected={selectedRobot} clear={()=>setSelectedRobot(null)}/></div>
      {view==='results'&&<><ScenarioMetrics state={state}/><MissionProgress state={state}/><SwarmMetrics state={state}/></>}
      {view==='experiments'&&<ExperimentPanel state={state}/>}
      {view==='training'&&<TrainingWorkspace algorithm={state?.algorithm??'classical'} canUseLearned={s.mode==='mission'}/>}
      {view==='settings'&&<EnvironmentEditor config={config} state={state} change={setConfig} connected={connected} apply={next=>send('reset',{config:next})} onSaved={()=>setSavedVersion(v=>v+1)}/>}
      </section>{(view==='simulation'||view==='settings')&&<aside className="settings-column">{view==='settings'&&<><MissionControls config={config} change={setConfig} connected={connected} apply={()=>send('reset',{config})} insert={obstacle=>send('obstacle',{obstacle})}/><ScenarioControls state={state} config={config} change={setConfig} connected={connected} send={send}/><SwarmControls config={config} change={setConfig} connected={connected} apply={()=>send('tune',{config:{mode:config.mode,sensor_range:config.sensor_range,communication_range:config.communication_range,separation_weight:config.separation_weight,alignment_weight:config.alignment_weight,cohesion_weight:config.cohesion_weight}})}/><section className="settings-card"><div className="panel-bar"><div><Settings2 size={17}/><strong>Configuration</strong></div><span className="subtle">Environment</span></div><div className="settings-body"><label>Robot population <span>{config.robot_count} robots</span><input aria-label="Robot population" type="range" min="1" max="80" value={config.robot_count} onChange={e=>setConfig({...config,robot_count:+e.target.value})}/></label><div className="range-ends"><span>1</span><span>80</span></div><label>Environment preset<div className="select-wrap"><select value={config.layout} onChange={e=>setConfig({...config,layout:e.target.value})}><option value="open">Open field</option><option value="warehouse">Warehouse</option><option value="maze">Maze</option><option value="random">Random obstacles</option><option value="custom">Custom layout</option><option value="blocks">Distributed blocks</option><option value="corridor">Parallel corridors</option><option value="empty">Open ground</option></select><ChevronDown size={15}/></div></label><div className="field-pair"><label>Width (m)<input type="number" min="12" max="60" value={config.width} onChange={e=>setConfig({...config,width:+e.target.value})}/></label><label>Depth (m)<input type="number" min="12" max="60" value={config.depth} onChange={e=>setConfig({...config,depth:+e.target.value})}/></label></div><label>Random seed<input type="number" min="0" max="4294967295" value={config.seed} onChange={e=>setConfig({...config,seed:+e.target.value})}/><small>Same configuration. Same initial state.</small></label><div className="field-pair"><label>Sensor (m)<input type="number" min=".5" max="10" step=".5" value={config.sensor_range} onChange={e=>setConfig({...config,sensor_range:+e.target.value})}/></label><label>Comms (m)<input type="number" min=".5" max="15" step=".5" value={config.communication_range} onChange={e=>setConfig({...config,communication_range:+e.target.value})}/></label></div><button className="apply" disabled={!connected} onClick={()=>send('reset',{config})}><RotateCcw size={15}/>Apply & reset environment</button><small className="config-note">{changed?'Configuration changes are pending.':'Configuration is applied.'}</small></div></section></>}
      {view==='simulation'&&<>
      <section className="settings-card"><div className="panel-bar"><div><Radio size={17}/><strong>View layers</strong></div></div><div className="layers"><Toggle label="Unexplored areas" detail="Dark tiles indicate unsurveyed cells" value={exploration} change={setExploration}/><Toggle label="Planned routes" detail="Local-map A* paths" value={routes} change={setRoutes}/><Toggle label="Mission objectives" detail="Goals, packages & stations" value={objectives} change={setObjectives}/><Toggle label="Robot identifiers" detail="Show individual robot IDs" value={ids} change={setIds}/><Toggle label="Movement directions" detail="Current heading" value={directions} change={setDirections}/><div className="communication-controls"><label>Communication visualization<select aria-label="Communication visualization" value={communicationMode} onChange={e=>setCommunicationMode(e.target.value as CommunicationMode)}><option value="off">Off</option><option value="selected">Selected Robot</option><option value="nearby">Nearby</option><option value="all">All</option></select></label><small>{communicationMode==='off'?'Lines hidden. Robot communication remains active.':communicationMode==='selected'?(selectedRobot===null?'Click a robot to show its links.':`Selected: R${String(selectedRobot+1).padStart(2,'0')}. Click empty space to clear.`):communicationMode==='nearby'?'Up to 40 closest links within 4 m; at most 3 per robot.':'All active communication links.'}</small>{communicationMode==='selected'&&selectedRobot!==null&&<button onClick={()=>setSelectedRobot(null)}>Clear selection</button>}</div><Toggle label="Trajectories" detail="Last 10 simulation seconds" value={paths} change={setPaths}/><Toggle label="Sensor ranges" detail={`${s.sensor_range.toFixed(1)} m radius`} value={sensors} change={setSensors}/><Toggle label="Communication ranges" detail={`${s.communication_range.toFixed(1)} m radius`} value={comms} change={setComms}/></div></section>
      <div className="foundation"><Shield size={20}/><div><strong>Local swarm intelligence</strong><p>{s.mode==='mission'?'Local-map A* navigation and task-local radio auctions.':s.mode==='swarm'?'Boids steering from local sensing and range-limited radio messages.':'Independent movement. Switch modes to enable local Boids steering.'}</p></div></div><div className="camera-help"><span>CAMERA CONTROLS</span><p>Drag to orbit · Scroll to zoom<br/>Right-drag to pan</p></div></>}</aside>}</div>
      <footer><span><i/>Python authoritative engine</span><span>Fixed Δt: 16.67 ms <b>·</b> State stream: 20 Hz <b>·</b> Local execution</span></footer>
    </main>
  </div>;
}
function Metric({label,value,unit,icon,detail}:{label:string;value:string;unit:string;icon:React.ReactNode;detail:string}){return <div className="metric"><div className="metric-title">{label}{icon}</div><div className="metric-value">{value}<span>{unit}</span></div><div className="metric-detail">{detail}</div></div>;}
function Toggle({label,detail,value,change}:{label:string;detail:string;value:boolean;change:(v:boolean)=>void}){return <label className="toggle-row"><div><strong>{label}</strong><small>{detail}</small></div><input type="checkbox" checked={value} onChange={e=>change(e.target.checked)}/></label>;}
createRoot(document.getElementById('root')!).render(<React.StrictMode><App/></React.StrictMode>);

import {useEffect,useRef,useState} from 'react';
import type {Config} from './types';

type Scenario={id:string;label:string;group:string;config:Config};

export function ScenarioPicker({connected,savedVersion,activeConfig,revision,apply}:{connected:boolean;savedVersion:number;activeConfig:Config|null;revision:number|undefined;apply:(config:Config)=>void}){
  const [scenarios,setScenarios]=useState<Scenario[]>([]);
  const [saved,setSaved]=useState<string[]>([]);
  const [selected,setSelected]=useState('');
  const [notice,setNotice]=useState('Choose a fixed setup or a saved custom map.');
  const [busy,setBusy]=useState(false);
  const loadedSignature=useRef('');

  useEffect(()=>{fetch('/api/scenarios').then(r=>{if(!r.ok)throw Error('Scenario list is unavailable');return r.json();}).then(setScenarios).catch(e=>setNotice(String(e)));},[]);
  useEffect(()=>{fetch('/api/environments').then(r=>{if(!r.ok)throw Error('Saved maps are unavailable');return r.json();}).then((rows:{name:string}[])=>setSaved(rows.map(r=>r.name))).catch(e=>setNotice(String(e)));},[savedVersion]);
  useEffect(()=>{if(selected&&activeConfig&&JSON.stringify(activeConfig)!==loadedSignature.current){setSelected('');setNotice('Configuration changed. Choose a scenario to load its fixed setup again.');}},[revision]);

  async function choose(value:string){
    if(!value||!connected)return;
    setBusy(true);
    try{
      const [kind,id]=value.split(':',2);
      let config:Config;
      let label:string;
      if(kind==='fixed'){
        const scenario=scenarios.find(item=>item.id===id);
        if(!scenario)throw Error('Scenario is unavailable');
        config=scenario.config;label=scenario.label;
      }else{
        const name=decodeURIComponent(id);
        const response=await fetch(`/api/environments/${encodeURIComponent(name)}`);
        if(!response.ok)throw Error('Saved map could not be loaded');
        config=await response.json();label=name;
      }
      apply(config);
      loadedSignature.current=JSON.stringify(config);
      setSelected(value);
      const tasks=config.mission==='none'?0:config.task_count;
      const obstacles=config.layout==='custom'?(config.custom_obstacles?.length??0):config.obstacle_count;
      setNotice(`${label} loaded. ${config.width} × ${config.depth} m · ${config.robot_count} robots · ${tasks} tasks · ${obstacles} obstacles. Simulation paused.`);
    }catch(e){setNotice(String(e));}
    finally{setBusy(false);}
  }

  return <section className="scenario-picker settings-card"><div className="panel-bar"><div><strong>Quick scenario</strong><span className="subtle">Fixed maps, missions, and challenges</span></div><span className="subtle">Choose to load</span></div>
    <div className="scenario-picker-body"><label htmlFor="quick-scenario">Map or challenge</label><select id="quick-scenario" aria-label="Map or challenge" value={selected} disabled={!connected||busy} onChange={e=>choose(e.target.value)}><option value="">Select a scenario</option>{['Maps','Missions','Disturbance challenges'].map(group=><optgroup key={group} label={group}>{scenarios.filter(s=>s.group===group).map(s=><option key={s.id} value={`fixed:${s.id}`}>{s.label}</option>)}</optgroup>)}<optgroup label="My saved maps">{saved.map(name=><option key={name} value={`saved:${encodeURIComponent(name)}`}>{name}</option>)}</optgroup></select><p role="status">{notice}</p></div>
  </section>;
}

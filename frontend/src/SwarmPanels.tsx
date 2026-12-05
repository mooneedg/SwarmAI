import { Radio, Settings2 } from 'lucide-react';
import type { Config, State } from './types';

export function SwarmControls({config,change,apply,connected}:{config:Config;change:(c:Config)=>void;apply:()=>void;connected:boolean}) {
  return <section className="settings-card"><div className="panel-bar"><div><Settings2 size={17}/><strong>Swarm behavior</strong></div></div><div className="settings-body">
    <label>Movement mode<select aria-label="Movement mode" value={config.mode} onChange={e=>change({...config,mode:e.target.value as Config['mode']})}><option value="independent">Independent movement</option><option value="swarm">Swarm intelligence</option><option value="mission" disabled={config.mission==='none'}>Mission navigation</option></select></label>
    {(['separation','alignment','cohesion'] as const).map(term=>{const key=`${term}_weight` as const;return <label key={term} className="behavior-weight">{term[0].toUpperCase()+term.slice(1)} weight <span>{config[key].toFixed(1)}</span><input aria-label={`${term} weight`} type="range" min="0" max="5" step=".1" value={config[key]} onChange={e=>change({...config,[key]:+e.target.value})}/></label>;})}
    <button className="apply" disabled={!connected} onClick={apply}>Apply mode, weights & ranges</button><small>Applies without reset. Environment fields use Apply & reset below.</small>
  </div></section>;
}

export function SwarmMetrics({state}:{state:State|null}) {
  const m=state?.metrics;
  const metrics=[
    ['Average separation',m?.average_separation==null?'—':m.average_separation.toFixed(2),'m','Mean distance across all robot pairs'],
    ['Cohesion radius',m?.cohesion_radius.toFixed(2)??'—','m','Mean distance to fleet center; lower means more compact'],
    ['Alignment',m?.alignment.toFixed(3)??'—','0–1','Magnitude of mean unit velocity; 1 means matching directions'],
    ['Delivered messages',m?.messages.toLocaleString()??'0','messages',`${m?.message_rate.toFixed(1)??'0'} messages/s · run average`],
    ['Communication volume',m?(m.communication_bytes/1024).toFixed(2):'0','KiB',`${m?.byte_rate.toFixed(0)??'0'} payload bytes/s · run average`],
    ['Active radio links',state?.communication_links.length.toString()??'0','pairs','Recent bidirectional exchanges within radio range'],
  ];
  return <section className="telemetry"><div className="panel-bar"><div><Radio size={17}/><strong>Swarm measurements</strong></div><span className="subtle">Observer metrics · not controller input</span></div><div className="swarm-metrics">{metrics.map(([label,value,unit,detail])=><div key={label} title={detail}><span>{label}</span><strong>{value}<small>{unit}</small></strong><p>{detail}</p></div>)}</div></section>;
}

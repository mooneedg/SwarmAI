import { useEffect,useMemo,useState } from 'react';
import { createRoot } from 'react-dom/client';
import type { State } from '../types';
import { BaselineScene } from './BaselineScene';
import { Scene } from '../Scene';
import type { CommunicationMode } from '../rendering/linkVisibility';
import '../style.css';
import { Probe,type RenderResult } from './Probe';

function Benchmark(){
  const caseName=new URLSearchParams(location.search).get('case')??'';
  const useOptimized=caseName.startsWith('optimized-');
  const display=(caseName.split('-')[1]||'all') as CommunicationMode;
  const [fixture,setFixture]=useState<State|null>(null),[index,setIndex]=useState(0),[result,setResult]=useState<RenderResult|null>(null),[busy,setBusy]=useState(false);
  const run=caseName?1:0,lines=display!=='off',optimized=useOptimized,mode=display;
  useEffect(()=>{fetch('/render-fixture.json').then(r=>r.json()).then(value=>setFixture({...value,running:true,speed:1,revision:0,type:'state'}));},[]);
  const frames=useMemo(()=>{
    if(!fixture)return [];
    return Array.from({length:200},(_,frame)=>{
      const k=Math.min(100,Math.floor(frame/2));
      const robots=fixture.robots.map((r,i)=>{const p=fixture.paths[i][k],prior=fixture.paths[i][Math.max(0,k-1)];return {...r,x:p[0],z:p[1],heading:Math.atan2(p[1]-prior[1],p[0]-prior[0])};});
      const links:[number,number][]=[];
      for(let i=0;i<robots.length;i++)for(let j=0;j<i;j++)if(Math.hypot(robots[i].x-robots[j].x,robots[i].z-robots[j].z)<=fixture.config.communication_range)links.push([j,i]);
      return {...fixture,robots,communication_links:links,steps:frame*3,time:frame*.05,paths:fixture.paths.map(p=>p.slice(0,k+1))};
    });
  },[fixture]);
  useEffect(()=>{if(!busy)return;const timer=setInterval(()=>setIndex(i=>(i+1)%200),50);return()=>clearInterval(timer);},[busy,run]);
  useEffect(()=>{if(fixture&&caseName)setBusy(true);},[fixture]);
  const state=frames[index];
  function start(useOptimized:boolean,display:CommunicationMode){location.assign(`/benchmark.html?case=${useOptimized?'optimized':'baseline'}-${display}`);}

  const common=state?{state,s:state.config,ids:true,sensors:false,comms:false,top:false,cameraReset:0,paths:true,directions:true,routes:true,objectives:true}:null;
  const probe=busy?<Probe done={sample=>{
    setResult(sample);setBusy(false);
    const results=JSON.parse(localStorage.getItem('swarm-render-benchmark-v1')??'{}');
    results[caseName]=sample;localStorage.setItem('swarm-render-benchmark-v1',JSON.stringify(results));
  }}/>:null;
  return <main><header style={{padding:12,height:112,boxSizing:'border-box',display:'block'}}><strong>SwarmAI / isolated render replay</strong><div style={{margin:'8px 0'}}>80 robots / seed 42 / 20 Hz updates / 2 s warmup + 8 s measurement / DPR up to 1.5</div>
    {[['Baseline All',false,'all'],['Baseline Off',false,'off'],['Optimized All',true,'all'],['Optimized Off',true,'off'],['Optimized Selected',true,'selected'],['Optimized Nearby',true,'nearby']].map(([name,opt,display])=><button key={String(name)} disabled={!state||busy} onClick={()=>start(Boolean(opt),display as CommunicationMode)} style={{marginRight:4,fontSize:12,padding:'5px 7px'}}>{String(name)}</button>)}<span style={{marginLeft:8,fontSize:12}}>{busy?'Measuring...':result?'Complete':'Ready'}</span></header>
    <div style={{height:'calc(100vh - 112px)',position:'relative'}}>{common&&run>0&&(optimized?<Scene key={`optimized-${run}`} {...common} communicationMode={mode} selectedRobot={mode==='selected'?0:null} onSelectRobot={()=>{}}>{probe}</Scene>:<BaselineScene key={`baseline-${run}`} {...common} links={lines}>{probe}</BaselineScene>)}</div>
    {result&&<pre data-testid="benchmark-result" style={{position:'absolute',bottom:8,right:8,background:'#152128ed',padding:8,fontSize:12,pointerEvents:'none'}}>{JSON.stringify(result,null,2)}</pre>}
    {result&&<details style={{position:'absolute',bottom:8,left:8,fontSize:12,background:'#152128ed',padding:8,maxWidth:400,maxHeight:240,overflow:'auto'}}><summary>Recorded cases</summary><pre data-testid="benchmark-history">{localStorage.getItem('swarm-render-benchmark-v1')}</pre></details>}
  </main>;
}
createRoot(document.getElementById('root')!).render(<Benchmark/>);

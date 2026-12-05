"""Paired, headless local experiments. Every result includes failures and timeouts."""
from dataclasses import asdict
import argparse,csv,hashlib,importlib.metadata,json,math,platform,statistics,time
from pathlib import Path
import numpy as np
from .simulation import Config,Simulation
from .marl.storage import atomic_json


def validate(settings):
    if not isinstance(settings,dict):raise ValueError('Experiment settings must be an object')
    algorithms=settings.get('algorithms',['independent','classical'])
    seeds=settings.get('seeds',[7,19])
    if not isinstance(algorithms,list) or not algorithms or len(set(algorithms))!=len(algorithms) or any(a not in ('independent','classical','ppo') for a in algorithms):raise ValueError('Invalid algorithms')
    if not isinstance(seeds,list) or not 1<=len(seeds)<=32 or len(set(seeds))!=len(seeds) or any(type(s) is not int or not 0<=s<=2**32-1 for s in seeds):raise ValueError('Invalid seeds')
    steps=settings.get('steps',1200)
    if type(steps) is not int or not 60<=steps<=20000:raise ValueError('Invalid step limit')
    base=settings.get('config',{})
    if not isinstance(base,dict) or 'seed' in base:raise ValueError('Use seeds outside the base configuration')
    Config(**{**base,'seed':seeds[0],'mode':'mission'})
    return algorithms,seeds,steps,base


def independent(sim):
    velocities=np.zeros_like(sim.velocities)
    sim.prepare_step()
    for i,p in enumerate(sim.positions):
        if not sim.active[i]:continue
        goal=np.asarray(sim.missions.target(i,p));delta=goal-p;distance=np.linalg.norm(delta)
        if distance>.15:velocities[i]=delta/distance*min(1.2,distance*2)
    return velocities


def summary(rows):
    result={}
    fields=('success','collisions','deadlocks','completion_time','travel_distance','throughput','communication_bytes','recovery_time','task_completion')
    for algorithm in sorted({r['algorithm'] for r in rows}):
        subset=[r for r in rows if r['algorithm']==algorithm];report={'cases':len(subset),'successes':sum(r['success'] for r in subset)}
        for field in fields:
            values=[float(r[field]) for r in subset if r[field] is not None]
            report[field]={'n':len(values),'mean':statistics.mean(values) if values else None,
                           'std':statistics.stdev(values) if len(values)>1 else 0. if values else None,
                           'ci95':[statistics.mean(values)-1.96*statistics.stdev(values)/math.sqrt(len(values)),statistics.mean(values)+1.96*statistics.stdev(values)/math.sqrt(len(values))] if len(values)>1 else None}
        result[algorithm]=report
    return result


def run(settings,folder):
    algorithms,seeds,limit,base=validate(settings)
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
    from .marl.manager import safe_checkpoint,read_json
    if 'ppo' in algorithms:
        from .marl.model import PolicyExecutor
    checkpoint=safe_checkpoint(settings.get('checkpoint')) if 'ppo' in algorithms else None
    def version(name):
        try:return importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:return None
    config_record={'algorithms':algorithms,'seeds':seeds,'steps':limit,'config':base,'checkpoint':str(checkpoint) if checkpoint else None,
                   'checkpoint_sha256':hashlib.sha256(checkpoint.read_bytes()).hexdigest() if checkpoint else None,
                   'python':platform.python_version(),'numpy':np.__version__,'scipy':version('scipy'),'fastapi':version('fastapi'),'software_version':'SwarmAI 0.7.0'}
    if checkpoint:
        import torch
        config_record['torch']=torch.__version__
    atomic_json(folder/'config.json',config_record)
    rows=[];started=time.perf_counter();total=len(algorithms)*len(seeds)
    def publish(status,error=None):
        atomic_json(folder/'result.json',{'status':status,'completed':len(rows),'total':total,'elapsed_seconds':time.perf_counter()-started,'config':config_record,'cases':rows,'summary':summary(rows),'error':error})
        if rows:
            with (folder/'cases.csv').open('w',newline='',encoding='utf-8') as handle:
                keys=[k for k in rows[0] if k!='configuration'];writer=csv.DictWriter(handle,fieldnames=keys);writer.writeheader()
                writer.writerows({k:r[k] for k in keys} for r in rows)
    publish('running')
    try:
        for seed in seeds:
            scenario=Config(**{**base,'seed':seed,'mode':'mission'})
            for algorithm in algorithms:
                if read_json(folder/'control.json',{}).get('action')=='stop':publish('stopped');return read_json(folder/'result.json')
                sim=Simulation(scenario);driver=PolicyExecutor(checkpoint) if algorithm=='ppo' else None
                for _ in range(limit):
                    velocity=independent(sim) if algorithm=='independent' else driver.velocities(sim) if driver else None
                    sim.step(velocity)
                    if sim.missions.state(sim.positions)['success']:break
                    if sim.steps%60==0 and read_json(folder/'control.json',{}).get('action')=='stop':break
                mission=sim.missions.state(sim.positions)
                row={'algorithm':algorithm,'seed':seed,'success':bool(mission['success']),'status':'success' if mission['success'] else 'unfinished',
                     'steps':sim.steps,'completion_time':mission['completion_time'] if mission['success'] else None,
                     'task_completion':mission['completion_fraction'],'collisions':sum(sim.collisions.values()),'deadlocks':mission['deadlocks'],
                     'travel_distance':sim.distance,'throughput':mission['counts']['completed']/max(sim.time,1e-9),
                     'communication_bytes':sim.radio.payload_bytes,'recovery_time':mission['recovery_time'],
                     'configuration':asdict(scenario)}
                rows.append(row);publish('running')
        publish('completed')
    except Exception as exc:publish('failed',f'{type(exc).__name__}: {exc}');raise
    return read_json(folder/'result.json')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();run(json.loads(args.config.read_text(encoding='utf-8')),args.output)

if __name__=='__main__':main()

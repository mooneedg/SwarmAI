"""Paired fresh-seed evaluation; reports actual outcomes, including failures."""
from dataclasses import asdict
from pathlib import Path
import math
import time
import numpy as np
import torch
from ..simulation import Config
from .config import TrainConfig
from .environment import MultiRobotEnv
from .model import load_checkpoint,deterministic
from .trainer import atomic_json,read_json,Stopped


def evaluate(checkpoint,output,episodes=8,episode_steps=384):
    if type(episodes) is not int or not 1<=episodes<=64 or type(episode_steps) is not int or not 16<=episode_steps<=4096:raise ValueError('Invalid evaluation limits')
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    model,payload=load_checkpoint(checkpoint);config=TrainConfig.parse(payload['training_config']);deterministic(config.seed)
    trained_seeds=set(range(config.seed,config.seed+100));rows=[];started=time.perf_counter()
    def publish(status,**extra):
        atomic_json(output/'evaluation.json',{'status':status,'cases_completed':len(rows),'total_cases':episodes,
                    'checkpoint':str(Path(checkpoint).resolve()),'elapsed_seconds':time.perf_counter()-started,'cases':rows,**extra})
    publish('running')
    try:
        for case in range(episodes):
            layout=('open','warehouse','random','maze')[case%4];mission=config.missions[(case//4)%len(config.missions)]
            for attempt in range(32):
                seed=config.seed+2000000+case+attempt*100
                assert seed not in trained_seeds
                extent=max(12,math.ceil(config.robots*1.4+2))
                scenario=Config(robot_count=config.robots,width=extent,depth=extent,layout=layout,seed=seed,mission=mission,mode='mission',
                                task_count=config.robots,obstacle_count=2+(case+attempt)%3,sensor_range=config.sensor_range,communication_range=config.communication_range)
                try:MultiRobotEnv(scenario,episode_steps,config.action_mode,config.observation_mode)
                except ValueError:
                    if attempt==31:raise
                    continue
                break
            results={}
            for algorithm in ('learned','classical'):
                env=MultiRobotEnv(scenario,episode_steps,config.action_mode,config.observation_mode)
                for _ in range(episode_steps):
                    control=read_json(output/'control.json',{})
                    if control.get('action')=='stop':raise Stopped()
                    if algorithm=='learned':
                        local,_=env.observe()
                        with torch.inference_mode():actions=model.actor(torch.from_numpy(local)).argmax(dim=-1).numpy()
                    else:actions=np.zeros(config.robots,dtype=np.int64)
                    _,terminal,truncated,info=env.step(actions,classical=algorithm=='classical')
                    if terminal or truncated:break
                results[algorithm]=info
            rows.append({'case':case,'seed':seed,'layout':layout,'mission':mission,'unseen_seed':True,'unseen_layout':layout not in config.layouts,
                         'configuration':asdict(scenario),**results});publish('running')
        summary={}
        for algorithm in ('learned','classical'):
            data=[row[algorithm] for row in rows]
            summary[algorithm]={'successes':sum(row['success'] for row in data),'episodes':len(data),'success_rate':float(np.mean([row['success'] for row in data])),
                                'mean_task_completion':float(np.mean([row['task_completion'] for row in data])),
                                'mean_episode_return':float(np.mean([row['episode_return'] for row in data])),
                                'mean_collisions':float(np.mean([row['collisions'] for row in data])),
                                'mean_deadlocks':float(np.mean([row['deadlocks'] for row in data])),
                                'mean_distance':float(np.mean([row['distance'] for row in data]))}
        publish('completed',summary=summary)
    except (Stopped,KeyboardInterrupt):publish('stopped')
    except Exception as exc:publish('failed',error=f'{type(exc).__name__}: {exc}');raise
    return read_json(output/'evaluation.json')

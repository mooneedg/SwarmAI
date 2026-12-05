from dataclasses import asdict
import json
from pathlib import Path
import time
import numpy as np
import torch
from .config import TrainConfig
from .environment import ScenarioFactory,MultiRobotEnv
from .features import OBS_SIZE,CRITIC_SIZE,action_table
from ..simulation import Config
from .model import SharedPPO,deterministic,save_checkpoint,load_checkpoint
from .ppo import gae,update as ppo_update
from .storage import atomic_json


def read_json(path,default=None):
    try:return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError,ValueError):return default


class Stopped(Exception):pass


def train(config:TrainConfig,run_dir,resume=None):
    run_dir=Path(run_dir);run_dir.mkdir(parents=True,exist_ok=True);deterministic(config.seed)
    atomic_json(run_dir/'config.json',config.dictionary())
    device=torch.device('cuda' if config.device in ('cuda','auto') and torch.cuda.is_available() else 'cpu')
    stage=0 if config.curriculum else 2
    factory=ScenarioFactory(config,stage);envs=[factory.create() for _ in range(config.environments)]
    model=SharedPPO(config.hidden_size,len(action_table(config.action_mode)),config.observation_mode).to(device)
    optimizer=torch.optim.Adam(model.parameters(),lr=config.learning_rate,eps=1e-5)
    if resume:
        model,payload=load_checkpoint(resume)
        if model.hidden!=config.hidden_size or model.action_count!=len(action_table(config.action_mode)) or model.observation_mode!=config.observation_mode:
            raise ValueError('Resume model schema differs from training configuration')
        model=model.to(device)
        optimizer=torch.optim.Adam(model.parameters(),lr=config.learning_rate,eps=1e-5)
        if payload.get('optimizer'):optimizer.load_state_dict(payload['optimizer'])
        for group in optimizer.param_groups:group['lr']=config.learning_rate
        if payload.get('torch_rng') is not None:torch.set_rng_state(payload['torch_rng'])
        if device.type=='cuda' and payload.get('cuda_rng') is not None:torch.cuda.set_rng_state_all(payload['cuda_rng'])
    initial=torch.cat([p.detach().flatten() for p in model.actor.parameters()]).clone()
    model.train();history=[];episodes=[];started=time.perf_counter();step_count=0;save_request=None;current_update=0;best_score=None;best_validation=None
    latest=run_dir/'checkpoints'/'latest.pt'

    def publish(status,**extra):
        atomic_json(run_dir/'progress.json',{'status':status,'update':current_update,'total_updates':config.updates,
                    'completed_updates':len(history),'curriculum_stage':factory.stage,'device':str(device),'cuda_fallback':config.device=='cuda' and device.type=='cpu','best_validation':best_validation,
                    'environment_steps':step_count,'agent_steps':step_count*config.robots,'elapsed_seconds':time.perf_counter()-started,
                    'completed_episodes':len(episodes),'success_rate':float(np.mean([e['success'] for e in episodes])) if episodes else None,
                    'mean_episode_return':float(np.mean([e['episode_return'] for e in episodes])) if episodes else None,
                    'history':history[-500:],'episodes':episodes[-100:],'scenarios_seen':factory.seen[-200:],
                    'checkpoint':str(latest.resolve()) if latest.exists() else None,**extra})

    def checkpoint(path=latest):
        save_checkpoint(path,model,optimizer,config,len(history),{'environment_steps':step_count,'completed_episodes':len(episodes)})

    def control():
        nonlocal save_request
        instruction=read_json(run_dir/'control.json',{})
        if instruction.get('action')=='stop':raise Stopped()
        if instruction.get('save_request') is not None and instruction['save_request']!=save_request:
            save_request=instruction['save_request'];checkpoint(run_dir/'checkpoints'/f'saved-{current_update}-{step_count}-{save_request[:8]}.pt')
        while instruction.get('action')=='pause':
            publish('paused');time.sleep(.2);instruction=read_json(run_dir/'control.json',{})
            if instruction.get('action')=='stop':raise Stopped()
            if instruction.get('save_request') is not None and instruction['save_request']!=save_request:
                save_request=instruction['save_request'];checkpoint(run_dir/'checkpoints'/f'saved-{current_update}-{step_count}-{save_request[:8]}.pt')

    def validate_policy():
        outcomes=[];model.eval()
        try:
            for case in range(config.validation_episodes):
                control()
                for attempt in range(32):
                    seed=config.seed+100000+case+attempt*100
                    scenario=Config(robot_count=config.robots,width=max(12,config.robots*2+2)+case%3,depth=max(12,config.robots*2+2)+case%3,
                                    layout=config.layouts[case%len(config.layouts)],seed=seed,mode='mission',mission=config.missions[case%len(config.missions)],
                                    task_count=config.robots,obstacle_count=1+case%4,sensor_range=config.sensor_range,communication_range=config.communication_range)
                    try:env=MultiRobotEnv(scenario,config.episode_steps,config.action_mode,config.observation_mode)
                    except ValueError:
                        if attempt==31:raise
                        continue
                    break
                for _ in range(config.episode_steps):
                    local,_=env.observe()
                    with torch.inference_mode():actions=model.actor(torch.from_numpy(local).to(device)).argmax(dim=-1).cpu().numpy()
                    _,done,truncated,info=env.step(actions)
                    if done or truncated:break
                outcomes.append({'seed':seed,'layout':scenario.layout,'mission':scenario.mission,'success':info['success'],
                                 'task_completion':info['task_completion'],'collisions':info['collisions']})
        finally:model.train()
        return {'successes':sum(x['success'] for x in outcomes),'cases':len(outcomes),
                'mean_completion':float(np.mean([x['task_completion'] for x in outcomes])),
                'mean_collisions':float(np.mean([x['collisions'] for x in outcomes])),'outcomes':outcomes}

    publish('running')
    try:
        for current_update in range(1,config.updates+1):
            fraction=(current_update-1)/config.updates
            wanted=(0 if fraction<.2 else 1 if fraction<.5 else 2) if config.curriculum else 2
            if wanted!=factory.stage:
                factory.stage=wanted;envs=[factory.create() for _ in range(config.environments)]
            storage={key:[] for key in ('local','central','actions','log_probs','values','rewards','next_values','terminated','ended')}
            component_totals={}
            for _ in range(config.rollout_steps):
                control()
                observed=[env.observe() for env in envs]
                local=np.stack([o[0] for o in observed]);central=np.stack([o[1] for o in observed])
                with torch.no_grad():
                    dist=model.distribution(torch.from_numpy(local).to(device));actions=dist.sample();log_probs=dist.log_prob(actions)
                    values=model.value(torch.from_numpy(central).to(device))
                rewards=[];next_values=[];terminated=[];ended=[]
                for index,env in enumerate(envs):
                    reward,terminal,truncated,info=env.step(actions[index].cpu().numpy())
                    for key,value in env.last_reward_components.items():component_totals[key]=component_totals.get(key,0.)+value
                    following=env.observe()[1]
                    with torch.no_grad():next_value=model.value(torch.from_numpy(following).to(device)).cpu().numpy()
                    rewards.append(reward);next_values.append(next_value)
                    terminated.append(np.full(config.robots,float(terminal),dtype=np.float32));ended.append(np.full(config.robots,float(terminal or truncated),dtype=np.float32))
                    if terminal or truncated:
                        episodes.append({**info,'terminated':terminal,'truncated':truncated});envs[index]=factory.create()
                for key,value in [('local',local),('central',central),('actions',actions.cpu().numpy()),('log_probs',log_probs.cpu().numpy()),('values',values.cpu().numpy()),
                                  ('rewards',np.stack(rewards)),('next_values',np.stack(next_values)),('terminated',np.stack(terminated)),('ended',np.stack(ended))]:storage[key].append(value)
                step_count+=config.environments
                if step_count%(config.environments*16)==0:publish('running',collecting=True)
            data={key:np.asarray(value) for key,value in storage.items()}
            advantages,returns=gae(data['rewards'],data['values'],data['next_values'],data['terminated'],data['ended'],config.gamma,config.gae_lambda)
            batch={key:data[key].reshape((-1,OBS_SIZE if key=='local' else CRITIC_SIZE)) if key in ('local','central') else data[key].reshape(-1)
                   for key in ('local','central','actions','log_probs','values')}
            batch.update(advantages=advantages.reshape(-1),returns=returns.reshape(-1))
            metrics=ppo_update(model,optimizer,batch,config,control)
            row={'update':current_update,'environment_steps':step_count,'curriculum_stage':factory.stage,
                 'reward_components':{key:value/(config.rollout_steps*config.environments) for key,value in component_totals.items()},
                 'mean_step_reward':float(data['rewards'].mean()),
                 'mean_episode_return':float(np.mean([e['episode_return'] for e in episodes[-20:]])) if episodes else None,
                 'success_rate':float(np.mean([e['success'] for e in episodes[-20:]])) if episodes else None,
                 'completed_episodes':len(episodes),**metrics}
            history.append(row)
            if factory.stage==2 and (current_update%config.validation_every==0 or current_update==config.updates):
                validation=validate_policy();row['validation']=validation
                score=(validation['successes'],validation['mean_completion'],-validation['mean_collisions'])
                if best_score is None or score>best_score:
                    best_score=score;best_validation={'update':current_update,**validation}
                    checkpoint(run_dir/'checkpoints'/'best.pt')
            with (run_dir/'metrics.jsonl').open('a',encoding='utf-8') as handle:handle.write(json.dumps(row,allow_nan=False)+'\n')
            if current_update%config.checkpoint_every==0:checkpoint();checkpoint(run_dir/'checkpoints'/f'update-{current_update:05}.pt')
            publish('running')
        checkpoint()
        delta=float(torch.linalg.vector_norm(torch.cat([p.detach().flatten() for p in model.actor.parameters()])-initial))
        publish('completed',actor_parameter_change=delta)
    except (Stopped,KeyboardInterrupt):checkpoint();publish('stopped')
    except Exception as exc:
        publish('failed',error=f'{type(exc).__name__}: {exc}');raise
    return read_json(run_dir/'progress.json')

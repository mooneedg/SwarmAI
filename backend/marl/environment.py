"""Headless multi-agent environment using the same fixed-step simulation."""
from dataclasses import asdict
import math
import numpy as np
from ..simulation import Config,Simulation
from .features import ACTIONS,ACTION_REPEAT,action_table,goal_for,observations,critic_observations,StallTracker


class MultiRobotEnv:
    def __init__(self,config,episode_steps=256,action_mode='legacy',observation_mode='legacy'):
        self.sim=Simulation(config);self.episode_steps=episode_steps;self.control_steps=0
        self.actions=action_table(action_mode);self.observation_mode=observation_mode
        self.returns=np.zeros(config.robot_count);self.stalls=StallTracker()
        self.scenario_record=None
        self.stalls.update(self.sim)

    def observe(self):
        local=observations(self.sim,self.observation_mode)
        return local,critic_observations(self.sim,local,self.episode_steps)

    def step(self,actions,classical=False):
        actions=np.asarray(actions)
        if actions.shape!=(self.sim.config.robot_count,) or not np.issubdtype(actions.dtype,np.integer) or np.any((actions<0)|(actions>=len(self.actions))):raise ValueError('Invalid discrete robot actions')
        sim=self.sim;sim.prepare_step();before=sim.positions.copy();start_tick=sim.steps
        old_deadlocks=np.array([a.navigator.deadlocks for a in sim.missions.agents])
        old_known=np.array([len(a.navigator.map.known) for a in sim.missions.agents])
        targets=np.array([goal_for(sim,i,self.observation_mode) for i in range(len(before))]);assigned=np.array([a.assignment is not None for a in sim.missions.agents])
        collisions=np.zeros(len(before));travel=np.zeros(len(before))
        for _ in range(ACTION_REPEAT):
            old=sim.positions.copy();sim.step(None if classical else self.actions[actions])
            travel+=np.linalg.norm(sim.positions-old,axis=1)
            for kind,i,j in sim.last_new_contacts:
                collisions[i]+=1
                if kind=='robot':collisions[j]+=1
        progress=np.linalg.norm(before-targets,axis=1)-np.linalg.norm(sim.positions-targets,axis=1)
        events=[e for e in sim.missions.events if e['time']>start_tick/60]
        completion=np.zeros(len(before));pickup=np.zeros(len(before))
        for event in events:
            if event['event'] in ('completed','delivered'):completion[event['robot']]+=1
            if event['event']=='pickup':pickup[event['robot']]+=1
        deadlocks=self.stalls.update(sim) if not classical else np.array([a.navigator.deadlocks for a in sim.missions.agents])-old_deadlocks
        # Dense directional feedback must outweigh the per-step travel cost.
        # Otherwise random motion and stopping have similar early returns.
        components={'goal_progress':5*progress*np.where(assigned,1.,.1),
                    'time':np.full(len(before),-.005),'travel':-.02*travel,
                    'unproductive_motion':-.03*travel*(progress<=.001),
                    'contacts':-2*collisions,'deadlocks':-deadlocks,
                    'task_completion':8*completion,'pickup':3*pickup,
                    'cooperation':np.full(len(before),2*completion.sum()/len(before)+.05*progress.mean())}
        if sim.config.mission in ('exploration','search_rescue'):
            new_known=np.array([len(a.navigator.map.known) for a in sim.missions.agents])-old_known
            components['discovery']=.02*np.maximum(new_known,0)
            for event in events:
                if event['event']=='discovered':components['discovery'][event['robot']]+=1
        report=sim.missions.state(sim.positions);terminated=bool(report['success'])
        if terminated:components['mission_success']=np.full(len(before),10.)
        reward=sum(components.values())
        self.last_reward_components={key:float(value.mean()) for key,value in components.items()}
        self.control_steps+=1;truncated=self.control_steps>=self.episode_steps and not terminated
        if self.scenario_record is not None:self.scenario_record['control_steps']=self.control_steps
        self.returns+=reward
        info={'success':terminated,'task_completion':report['completion_fraction'],'collisions':sum(sim.collisions.values()),
              'deadlocks':report['deadlocks'],'distance':sim.distance,'simulation_seconds':sim.time,
              'episode_return':float(self.returns.mean()),'configuration':asdict(sim.config)}
        return reward.astype(np.float32),terminated,truncated,info


class ScenarioFactory:
    def __init__(self,training,stage=2):
        self.training=training;self.index=0;self.rng=np.random.default_rng(training.seed)
        self.stage=stage
        self.seeds=tuple(range(training.seed,training.seed+10000))
        self.seen=[]

    def create(self):
        layouts=('open',) if self.stage==0 else ('open','warehouse') if self.stage==1 else self.training.layouts
        missions=('destination',) if self.stage<2 else self.training.missions
        layout=layouts[self.index%len(layouts)]
        mission=missions[(self.index//len(layouts))%len(missions)]
        self.index+=1
        for attempt in range(64):
            seed=int(self.rng.choice(self.seeds))
            extent=max(12,math.ceil(self.training.robots*1.4+2))+int(self.rng.integers(0,4)) if self.stage==2 else max(12,math.ceil(self.training.robots*1.4+2))
            config=Config(robot_count=self.training.robots,width=extent,depth=extent,layout=layout,seed=seed,mode='mission',mission=mission,
                          task_count=self.training.robots,obstacle_count=0 if self.stage==0 else int(self.rng.integers(0,5)),sensor_range=self.training.sensor_range,
                          communication_range=self.training.communication_range,formation='line')
            try:env=MultiRobotEnv(config,self.training.episode_steps,self.training.action_mode,self.training.observation_mode)
            except ValueError:
                if attempt==63:raise
                continue
            env.scenario_record={'seed':seed,'layout':layout,'mission':mission,'obstacles':config.obstacle_count,'control_steps':0,'stage':self.stage}
            self.seen.append(env.scenario_record)
            return env

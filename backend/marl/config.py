from dataclasses import dataclass,asdict
import math


@dataclass(frozen=True)
class TrainConfig:
    seed:int=42
    updates:int=20
    rollout_steps:int=128
    environments:int=2
    robots:int=3
    episode_steps:int=256
    learning_rate:float=.0003
    gamma:float=.99
    gae_lambda:float=.95
    clip_epsilon:float=.2
    epochs:int=4
    minibatch_size:int=128
    entropy_coef:float=.01
    value_coef:float=.5
    max_grad_norm:float=.5
    target_kl:float=.03
    hidden_size:int=64
    checkpoint_every:int=1
    layouts:tuple=('open','warehouse','random')
    missions:tuple=('destination','warehouse','resource','formation')
    sensor_range:float=4
    communication_range:float=8
    curriculum:bool=False
    action_mode:str='legacy'
    observation_mode:str='legacy'
    device:str='cpu'
    validation_every:int=30
    validation_episodes:int=4

    def __post_init__(self):
        if type(self.curriculum) is not bool:raise ValueError('curriculum must be boolean')
        if self.action_mode not in ('legacy','fine') or self.observation_mode not in ('legacy','local','waypoint') or self.device not in ('cpu','auto','cuda'):
            raise ValueError('Invalid action, observation, or compute mode')
        bounds={'seed':(0,1000000),'updates':(1,10000),'rollout_steps':(8,2048),'environments':(1,8),
                'robots':(1,16),'episode_steps':(16,4096),'epochs':(1,20),'minibatch_size':(8,8192),
                'hidden_size':(16,256),'checkpoint_every':(1,1000),'validation_every':(1,10000),'validation_episodes':(1,16)}
        for key,(low,high) in bounds.items():
            value=getattr(self,key)
            if type(value) is not int or not low<=value<=high:raise ValueError(f'{key} must be an integer in {low}–{high}')
        for key,low,high in [('learning_rate',1e-6,.01),('gamma',.8,.9999),('gae_lambda',0,1),('clip_epsilon',.01,.5),
                             ('entropy_coef',0,.2),('value_coef',0,2),('max_grad_norm',.01,10),('target_kl',.001,1),
                             ('sensor_range',1,10),('communication_range',.5,15)]:
            value=getattr(self,key)
            if type(value) not in (int,float) or not math.isfinite(value) or not low<=value<=high:raise ValueError(f'Invalid {key}')
        if not self.layouts or len(self.layouts)>4 or any(x not in ('open','warehouse','random','maze') for x in self.layouts):raise ValueError('Invalid training layouts')
        if not self.missions or len(self.missions)>6 or any(x not in ('destination','warehouse','resource','formation','search_rescue','exploration') for x in self.missions):raise ValueError('Invalid training missions')
        if self.rollout_steps*self.environments*self.robots>131072:raise ValueError('Rollout batch is too large for this local trainer')

    def dictionary(self):return asdict(self)

    @classmethod
    def parse(cls, value):
        if not isinstance(value,dict):raise ValueError('Training configuration must be an object')
        value=dict(value)
        for key in ('layouts','missions'):
            if key in value:
                if not isinstance(value[key],(list,tuple)):raise ValueError(f'{key} must be a list')
                value[key]=tuple(value[key])
        return cls(**value)

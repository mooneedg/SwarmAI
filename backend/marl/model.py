"""Parameter-shared categorical actor and a separate centralized value network."""
from pathlib import Path
import random
import os
import numpy as np
import torch
from torch import nn
from torch.distributions import Categorical
from .features import OBS_SIZE,CRITIC_SIZE,OBS_VERSION,ACTIONS,FINE_ACTIONS,ACTION_REPEAT,observations,StallTracker
from .storage import replace


def deterministic(seed):
    os.environ.setdefault('CUBLAS_WORKSPACE_CONFIG',':4096:8')
    random.seed(seed);np.random.seed(seed);torch.manual_seed(seed)
    if torch.cuda.is_available():torch.cuda.manual_seed_all(seed)
    torch.set_num_threads(1);torch.use_deterministic_algorithms(True)


def network(inputs,outputs,hidden):
    layers=nn.Sequential(nn.Linear(inputs,hidden),nn.Tanh(),nn.Linear(hidden,hidden),nn.Tanh(),nn.Linear(hidden,outputs))
    for layer in layers:
        if isinstance(layer,nn.Linear):nn.init.orthogonal_(layer.weight,np.sqrt(2));nn.init.constant_(layer.bias,0)
    return layers


class SharedPPO(nn.Module):
    def __init__(self,hidden=64,action_count=len(ACTIONS),observation_mode='legacy'):
        super().__init__();self.hidden=hidden;self.action_count=action_count;self.observation_mode=observation_mode
        self.actor=network(OBS_SIZE,action_count,hidden);self.critic=network(CRITIC_SIZE,1,hidden)
        nn.init.orthogonal_(self.actor[-1].weight,.01)

    def distribution(self,local):return Categorical(logits=self.actor(local))
    def value(self,central):return self.critic(central).squeeze(-1)


def save_checkpoint(path,model,optimizer,config,update,extra=None):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    version={'legacy':1,'local':2,'waypoint':3}[model.observation_mode]
    payload={'format_version':1,'observation_version':version,'observation_size':OBS_SIZE,'critic_size':CRITIC_SIZE,
             'action_count':model.action_count,'hidden_size':model.hidden,'model':model.state_dict(),
             'optimizer':optimizer.state_dict() if optimizer else None,'training_config':config.dictionary(),
             'update':update,'torch_version':str(torch.__version__),'torch_rng':torch.get_rng_state(),
             'cuda_rng':torch.cuda.get_rng_state_all() if torch.cuda.is_available() else None,'extra':extra or {}}
    temporary=path.with_suffix('.tmp');torch.save(payload,temporary);replace(temporary,path)


def load_checkpoint(path):
    payload=torch.load(Path(path),map_location='cpu',weights_only=True)
    if not isinstance(payload,dict) or payload.get('format_version')!=1 or payload.get('observation_version') not in (1,2,3) or payload.get('observation_size')!=OBS_SIZE or payload.get('critic_size')!=CRITIC_SIZE or payload.get('action_count') not in (len(ACTIONS),len(FINE_ACTIONS)):
        raise ValueError('Incompatible model observation/action schema')
    hidden=payload.get('hidden_size')
    if type(hidden) is not int or not 16<=hidden<=256:raise ValueError('Invalid checkpoint network size')
    model=SharedPPO(hidden,payload['action_count'],{1:'legacy',2:'local',3:'waypoint'}[payload['observation_version']]);model.load_state_dict(payload['model'],strict=True)
    if not all(torch.isfinite(parameter).all() for parameter in model.parameters()):raise ValueError('Checkpoint contains non-finite weights')
    model.eval();return model,payload


class PolicyExecutor:
    def __init__(self,path):
        torch.set_num_threads(1)
        self.model,self.metadata=load_checkpoint(path);self.path=str(path);self.sim_id=None;self.last_tick=-999
        self.current=None;self.stalls=StallTracker()

    def velocities(self,sim):
        if id(sim)!=self.sim_id or sim.steps-self.last_tick>=ACTION_REPEAT or sim.steps<self.last_tick:
            local=observations(sim,self.model.observation_mode)
            with torch.inference_mode():actions=self.model.actor(torch.from_numpy(local)).argmax(dim=-1).numpy()
            table=ACTIONS if self.model.action_count==len(ACTIONS) else FINE_ACTIONS
            self.current=table[actions].copy();self.last_tick=sim.steps;self.sim_id=id(sim)
            self.stalls.update(sim)
        return self.current
